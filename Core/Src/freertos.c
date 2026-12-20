/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "cmsis_os.h"
#include "queue.h"          /* xQueueOverwrite / xQueuePeek for the mailbox */
#include "tim.h"            /* htim1..htim4 */
#include "usart.h"          /* huart1, huart2 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* ---- values carried on the radio + UART links ---- */
typedef enum { DIR_NEUTRAL = 0, DIR_FORWARD = 1, DIR_REVERSE = 2 } Dir_t;
typedef enum { STEER_CENTER = 0, STEER_LEFT = 1, STEER_RIGHT = 2 } Steer_t;

/* ---- RGB colours: bit0 = R, bit1 = G, bit2 = B ---- */
typedef enum {
  RGB_OFF = 0, RGB_RED = 1, RGB_GREEN = 2, RGB_YELLOW = 3,
  RGB_BLUE = 4, RGB_MAGENTA = 5, RGB_CYAN = 6, RGB_WHITE = 7
} RgbColor_t;

/* one decoded command from the glove (via rover ESP32 + UART) */
typedef struct {
  uint8_t dir;    /* Dir_t   */
  uint8_t steer;  /* Steer_t */
  uint8_t seq;    /* rolling counter from the glove */
} Command_t;

/* what the motor task must apply right now (newest one wins) */
typedef struct {
  uint8_t dir;    /* Dir_t   */
  uint8_t steer;  /* Steer_t */
  uint8_t duty;   /* 0-100 % */
} Setpoint_t;

typedef enum {
  ST_STOP = 0,    /* no link: motor off, wheels centred   */
  ST_NEUTRAL,     /* 3 fingers (or any other hand shape)  */
  ST_FORWARD,     /* 1 finger                             */
  ST_REVERSE,     /* 2 fingers                            */
  ST_WALL         /* hand says forward, wall ahead: refused */
} RoverState_t;

/* shared status record, guarded by statusMutexHandle */
typedef struct {
  RoverState_t state;
  uint8_t      steer;
  uint8_t      link_ok;
  uint16_t     dist_cm;
  uint32_t     frames_ok;
  uint32_t     frames_bad;
} RoverStatus_t;

typedef struct { uint16_t freq; uint16_t ms; } Note_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* #################################################################
 * ###  TEST SELECTOR  (picks FINAL APP or one HARDWARE TEST)    ###
 * ################################################################# */
/* =================================================================
 * BUILD MODE - change this ONE number, rebuild, flash.
 *   0 = FINAL APPLICATION (5 FreeRTOS tasks)
 *   1 = Test 1: board alive (LD2 blinks, "hello" on the PC terminal)
 *   2 = Test 2: RGB LED colours + buzzer scale
 *   3 = Test 3: steering servo (centre / left / right)
 *   4 = Test 4: rear motor (forward / coast / reverse) - WHEELS UP!
 *   5 = Test 5: ultrasonic distance printout
 *   6 = Test 6: UART link from the rover ESP32 (prints decoded frames)
 * ================================================================= */
#define ROVER_MODE               0   /* <-- 0 = real rover, 1..6 = TEST */
/* ###  END TEST SELECTOR  ######################################### */

/* ---- peripherals (handles come from tim.h / usart.h) ---- */
#define MOTOR_TIM                htim1               /* PA8  D7  TIM1_CH1  1 kHz   */
#define MOTOR_TIM_CH             TIM_CHANNEL_1
#define BUZZER_TIM               htim2               /* PB10 D6  TIM2_CH3  tone    */
#define BUZZER_TIM_CH            TIM_CHANNEL_3
#define SERVO_TIM                htim3               /* PC7  D9  TIM3_CH2  50 Hz   */
#define SERVO_TIM_CH             TIM_CHANNEL_2
#define ECHO_TIM                 htim4               /* PB6  D10 TIM4_CH1  capture */
#define ECHO_TIM_CH              TIM_CHANNEL_1
#define ECHO_TIM_ACTIVE_CH       HAL_TIM_ACTIVE_CHANNEL_1
#define ESP_UART                 huart1              /* PA9 TX (D8), PA10 RX (D2)  */
#define DEBUG_UART               huart2              /* ST-LINK virtual COM port   */

/* ---- plain GPIO outputs (must be GPIO_Output in the .ioc) ---- */
#define MOTOR_IN1_PORT           GPIOB               /* PB5 D4 */
#define MOTOR_IN1_PIN            GPIO_PIN_5
#define MOTOR_IN2_PORT           GPIOB               /* PB4 D5 */
#define MOTOR_IN2_PIN            GPIO_PIN_4
#define US_TRIG_PORT             GPIOA               /* PA7 D11 */
#define US_TRIG_PIN              GPIO_PIN_7
#define LED_R_PORT               GPIOA               /* PA4 A2 (new RGB module: red and blue legs are swapped) */
#define LED_R_PIN                GPIO_PIN_4
#define LED_G_PORT               GPIOA               /* PA1 A1 */
#define LED_G_PIN                GPIO_PIN_1
#define LED_B_PORT               GPIOA               /* PA0 A0 */
#define LED_B_PIN                GPIO_PIN_0
#define LD2_PORT                 GPIOA               /* PA5 D13, on-board green LED */
#define LD2_PIN                  GPIO_PIN_5

/* 1 if your RGB module is COMMON ANODE (colour turns ON when the pin is LOW) */
#define RGB_ACTIVE_LOW           0

/* ---- motor (TIM1: 80 MHz / 80 = 1 MHz, ARR 999 -> 1 kHz) ---- */
#define MOTOR_PWM_MAX            999u    /* = TIM1 ARR */
#define MOTOR_DRIVE_DUTY_PCT     100u    /* the one driving speed (0-100) */
#define MOTOR_SWAP_DIRECTION     1       /* 1 if "forward" drives backwards */
#define MOTOR_REVERSAL_PAUSE_MS  150u    /* coast before changing direction */

/* ---- servo (TIM3: 1 MHz tick, ARR 19999 -> 50 Hz) ---- */
#define SERVO_CENTER_US          1500u   /* tune in Test 3 */
#define SERVO_LEFT_US            1250u   /* tune in Test 3 */
#define SERVO_RIGHT_US           1800u   /* tune in Test 3 */
#define SERVO_MIN_US             900u    /* hard safety limits */
#define SERVO_MAX_US             2100u

/* ---- buzzer (TIM2: 1 MHz tick, ARR = 1e6/f - 1) ---- */
#define BUZZER_TICK_HZ           1000000u

/* ---- ultrasonic (TIM4: 1 MHz tick = 1 us) ---- */
#define US_PERIOD_MS             60u     /* HC-SR04 needs >= 60 ms between pings */
#define US_ECHO_TIMEOUT_MS       40u
#define US_NO_ECHO_CM            400u    /* reported when nothing is in range */
#define WALL_STOP_CM             20u     /* closer than this = wall ahead */
#define WALL_CLEAR_CM            28u     /* must back off past this to clear */
#define WALL_CONFIRM_COUNT       2u      /* readings in a row to change state */

/* ---- link / failsafe ---- */
#define FRAME_START_BYTE         0xAAu
#define FRAME_LEN                5u      /* AA dir steer seq chk */
#define LINK_TIMEOUT_MS          300u    /* no valid frame for this long -> STOP */

/* ---- task periods ---- */
#define CONTROL_WAIT_MS          50u
#define MOTOR_PERIOD_MS          20u
#define FEEDBACK_PERIOD_MS       20u
#define DEBUG_PRINT_PERIOD_MS    500u

/* ---- event flag bits (roverEventsHandle) ---- */
#define EVT_WALL_AHEAD           (1u << 0)

#define ROVER_UNUSED             __attribute__((unused))
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
/* RTOS objects (tasks, queues, semaphore, mutex, event flags) are declared in
   CubeMX. Their handles are in the "Definitions for ..." block just below:
     uartByteQueueHandle    USART1 ISR -> uartRxTask, raw bytes
     cmdQueueHandle         uartRxTask -> controlTask, Command_t
     setpointMailboxHandle  controlTask -> motorTask, 1 slot, overwrite
     echoSemHandle          TIM4 capture ISR -> ultrasonicTask
     statusMutexHandle      guards g_status
     roverEventsHandle      EVT_WALL_AHEAD: ultrasonicTask -> controlTask */

static RoverStatus_t      g_status;         /* protected by statusMutexHandle */
static volatile uint16_t  g_echo_width_us;  /* last echo width, written by the ISR */
static volatile uint32_t  g_frames_ok, g_frames_bad;

/* ISR-side state for the drivers */
static volatile uint8_t   s_waiting_falling = 0;  /* echo: 0 = wait rising, 1 = wait falling */
static volatile uint16_t  s_rise_time = 0;
static uint8_t            s_rx_byte;              /* USART1 1-byte receive buffer */

/* USER CODE END Variables */
/* Definitions for uartRxTask */
osThreadId_t uartRxTaskHandle;
const osThreadAttr_t uartRxTask_attributes = {
  .name = "uartRxTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for controlTask */
osThreadId_t controlTaskHandle;
const osThreadAttr_t controlTask_attributes = {
  .name = "controlTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for motorTask */
osThreadId_t motorTaskHandle;
const osThreadAttr_t motorTask_attributes = {
  .name = "motorTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ultrasonicTask */
osThreadId_t ultrasonicTaskHandle;
const osThreadAttr_t ultrasonicTask_attributes = {
  .name = "ultrasonicTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for feedbackTask */
osThreadId_t feedbackTaskHandle;
const osThreadAttr_t feedbackTask_attributes = {
  .name = "feedbackTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for testTask */
osThreadId_t testTaskHandle;
const osThreadAttr_t testTask_attributes = {
  .name = "testTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for uartByteQueue */
osMessageQueueId_t uartByteQueueHandle;
const osMessageQueueAttr_t uartByteQueue_attributes = {
  .name = "uartByteQueue"
};
/* Definitions for cmdQueue */
osMessageQueueId_t cmdQueueHandle;
const osMessageQueueAttr_t cmdQueue_attributes = {
  .name = "cmdQueue"
};
/* Definitions for setpointMailbox */
osMessageQueueId_t setpointMailboxHandle;
const osMessageQueueAttr_t setpointMailbox_attributes = {
  .name = "setpointMailbox"
};
/* Definitions for statusMutex */
osMutexId_t statusMutexHandle;
const osMutexAttr_t statusMutex_attributes = {
  .name = "statusMutex"
};
/* Definitions for echoSem */
osSemaphoreId_t echoSemHandle;
const osSemaphoreAttr_t echoSem_attributes = {
  .name = "echoSem"
};
/* Definitions for roverEvents */
osEventFlagsId_t roverEventsHandle;
const osEventFlagsAttr_t roverEvents_attributes = {
  .name = "roverEvents"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void RoverApp_Init(void);                 /* called at the end of MX_FREERTOS_Init (RTOS_EVENTS) */

/* drivers (HAL only) */
static void HW_Init(void);
static void Motor_Coast(void);
static void Motor_Set(Dir_t dir, uint8_t duty_pct);
static void Servo_SetPulseUs(uint16_t pulse_us);
static void Servo_Steer(Steer_t steer);
static void Buzzer_Tone(uint16_t freq_hz);
static void Rgb_Set(RgbColor_t colour);
static void Led2_Toggle(void);
static void Delay_us(uint16_t us);
static void Ultrasonic_Trigger(void);
static void EspLink_StartRx(void);
static void EspLink_Send(const uint8_t *data, uint16_t len);   /* only called by TEST 6 */

/* app helpers */
static bool        Link_ParseByte(uint8_t byte, Command_t *out);
static void        Status_Get(RoverStatus_t *copy);
static const char *State_Name(RoverState_t s);

/* the six task functions (StartUartRxTask ... StartTestTask) are declared by CubeMX below */

/* >>> TEST CODE: hardware test prototypes (only used when ROVER_MODE != 0) */
static void RoverTest_Run(int test_id);
/* <<< END TEST CODE */
/* USER CODE END FunctionPrototypes */

void StartUartRxTask(void *argument);
void StartControlTask(void *argument);
void StartMotorTask(void *argument);
void StartUltrasonicTask(void *argument);
void StartFeedbackTask(void *argument);
void StartTestTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
  /* A task ran out of stack (configCHECK_FOR_STACK_OVERFLOW = 2).
     Stop the motor, show MAGENTA, and halt here for the debugger. */
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  Motor_Coast();
  Rgb_Set(RGB_MAGENTA);
  for (;;) { }
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of statusMutex */
  statusMutexHandle = osMutexNew(&statusMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of echoSem */
  echoSemHandle = osSemaphoreNew(1, 0, &echoSem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of uartByteQueue */
  uartByteQueueHandle = osMessageQueueNew (64, sizeof(uint8_t), &uartByteQueue_attributes);

  /* creation of cmdQueue */
  cmdQueueHandle = osMessageQueueNew (8, sizeof(Command_t), &cmdQueue_attributes);

  /* creation of setpointMailbox */
  setpointMailboxHandle = osMessageQueueNew (1, sizeof(Setpoint_t), &setpointMailbox_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of uartRxTask */
  uartRxTaskHandle = osThreadNew(StartUartRxTask, NULL, &uartRxTask_attributes);

  /* creation of controlTask */
  controlTaskHandle = osThreadNew(StartControlTask, NULL, &controlTask_attributes);

  /* creation of motorTask */
  motorTaskHandle = osThreadNew(StartMotorTask, NULL, &motorTask_attributes);

  /* creation of ultrasonicTask */
  ultrasonicTaskHandle = osThreadNew(StartUltrasonicTask, NULL, &ultrasonicTask_attributes);

  /* creation of feedbackTask */
  feedbackTaskHandle = osThreadNew(StartFeedbackTask, NULL, &feedbackTask_attributes);

  /* creation of testTask */
  testTaskHandle = osThreadNew(StartTestTask, NULL, &testTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Create the event(s) */
  /* creation of roverEvents */
  roverEventsHandle = osEventFlagsNew(&roverEvents_attributes);

  /* USER CODE BEGIN RTOS_EVENTS */
  /* Gesture Rover: every RTOS object above now exists. Reset the shared
     status, put a safe setpoint in the mailbox and start the hardware
     (PWM, input capture, UART RX). The tasks start running at osKernelStart(). */
  RoverApp_Init();
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartUartRxTask */
/* ======================================================================= */
/*  P5  UartRx: rebuilds + checks every frame, pushes Command_t            */
/* ======================================================================= */
/**
  * @brief  Function implementing the uartRxTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartUartRxTask */
void StartUartRxTask(void *argument)
{
  /* USER CODE BEGIN StartUartRxTask */
  (void)argument;
  /* test build (ROVER_MODE 1..6): only testTask runs, this task ends itself */
  if (ROVER_MODE != 0) { osThreadExit(); }

  uint8_t byte;
  Command_t cmd;

  for (;;) {
    if (osMessageQueueGet(uartByteQueueHandle, &byte, NULL, osWaitForever) != osOK) continue;
    if (!Link_ParseByte(byte, &cmd)) continue;

    if (osMessageQueuePut(cmdQueueHandle, &cmd, 0, 0) != osOK) {
      Command_t oldest;                                   /* queue full: drop the oldest */
      osMessageQueueGet(cmdQueueHandle, &oldest, NULL, 0);
      osMessageQueuePut(cmdQueueHandle, &cmd, 0, 0);
    }
  }
  /* USER CODE END StartUartRxTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/* ======================================================================= */
/*  P4  Control: state machine + wall check + link failsafe                */
/* ======================================================================= */
/**
* @brief Function implementing the controlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  (void)argument;
  /* test build (ROVER_MODE 1..6): only testTask runs, this task ends itself */
  if (ROVER_MODE != 0) { osThreadExit(); }

  Command_t last = { DIR_NEUTRAL, STEER_CENTER, 0 };
  uint32_t  last_rx_tick = 0;
  bool      ever_heard = false;

  for (;;) {
    Command_t cmd;
    if (osMessageQueueGet(cmdQueueHandle, &cmd, NULL, CONTROL_WAIT_MS) == osOK) {
      while (osMessageQueueGet(cmdQueueHandle, &cmd, NULL, 0) == osOK) { }   /* keep only the newest */
      last = cmd;
      last_rx_tick = osKernelGetTickCount();
      ever_heard = true;
    }

    bool link_ok = ever_heard && ((osKernelGetTickCount() - last_rx_tick) < LINK_TIMEOUT_MS);
    bool wall    = (osEventFlagsGet(roverEventsHandle) & EVT_WALL_AHEAD) != 0;

    RoverState_t state;
    Setpoint_t sp = { DIR_NEUTRAL, STEER_CENTER, 0 };

    if (!link_ok) {
      state = ST_STOP;                                    /* failsafe: stop, wheels straight */
    } else {
      sp.steer = last.steer;                              /* turns always get through */
      if (last.dir == DIR_FORWARD) {
        if (wall) {
          state = ST_WALL;                                /* refused: forced neutral */
        } else {
          state = ST_FORWARD;
          sp.dir = DIR_FORWARD; sp.duty = MOTOR_DRIVE_DUTY_PCT;
        }
      } else if (last.dir == DIR_REVERSE) {
        state = ST_REVERSE;                               /* reverse always allowed */
        sp.dir = DIR_REVERSE; sp.duty = MOTOR_DRIVE_DUTY_PCT;
      } else {
        state = ST_NEUTRAL;
      }
    }

    xQueueOverwrite((QueueHandle_t)setpointMailboxHandle, &sp);   /* mailbox: newest wins */

    osMutexAcquire(statusMutexHandle, osWaitForever);
    g_status.state      = state;
    g_status.steer      = sp.steer;
    g_status.link_ok    = link_ok;
    g_status.frames_ok  = g_frames_ok;
    g_status.frames_bad = g_frames_bad;
    osMutexRelease(statusMutexHandle);
  }
  /* USER CODE END StartControlTask */
}

/* USER CODE BEGIN Header_StartMotorTask */
/* ======================================================================= */
/*  P3  Motor + servo (periodic 20 ms)                                     */
/* ======================================================================= */
/**
* @brief Function implementing the motorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
  (void)argument;
  /* test build (ROVER_MODE 1..6): only testTask runs, this task ends itself */
  if (ROVER_MODE != 0) { osThreadExit(); }

  uint8_t  applied_dir = DIR_NEUTRAL;
  uint32_t next = osKernelGetTickCount();

  for (;;) {
    Setpoint_t sp;
    if (xQueuePeek((QueueHandle_t)setpointMailboxHandle, &sp, 0) != pdPASS) {
      sp.dir = DIR_NEUTRAL; sp.steer = STEER_CENTER; sp.duty = 0;
    }

    /* forward <-> reverse: coast first to protect the gearbox */
    if (sp.dir != applied_dir && applied_dir != DIR_NEUTRAL && sp.dir != DIR_NEUTRAL) {
      Motor_Coast();
      osDelay(MOTOR_REVERSAL_PAUSE_MS);
      next = osKernelGetTickCount();
    }

    Motor_Set((Dir_t)sp.dir, sp.duty);
    Servo_Steer((Steer_t)sp.steer);
    applied_dir = sp.dir;

    next += MOTOR_PERIOD_MS;
    osDelayUntil(next);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartUltrasonicTask */
/* ======================================================================= */
/*  P2  Ultrasonic (periodic 60 ms, hysteresis on the wall flag)           */
/* ======================================================================= */
/**
* @brief Function implementing the ultrasonicTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUltrasonicTask */
void StartUltrasonicTask(void *argument)
{
  /* USER CODE BEGIN StartUltrasonicTask */
  (void)argument;
  /* test build (ROVER_MODE 1..6): only testTask runs, this task ends itself */
  if (ROVER_MODE != 0) { osThreadExit(); }

  uint8_t  near_count = 0, clear_count = 0;
  bool     wall = false;
  uint32_t next = osKernelGetTickCount();

  for (;;) {
    osSemaphoreAcquire(echoSemHandle, 0);                      /* throw away a stale echo */
    Ultrasonic_Trigger();

    uint16_t cm = US_NO_ECHO_CM;
    if (osSemaphoreAcquire(echoSemHandle, US_ECHO_TIMEOUT_MS) == osOK) {
      uint32_t c = g_echo_width_us / 58u;
      cm = (c > US_NO_ECHO_CM) ? US_NO_ECHO_CM : (uint16_t)c;
    }

    if (cm < WALL_STOP_CM)       { near_count++;  clear_count = 0; }
    else if (cm > WALL_CLEAR_CM) { clear_count++; near_count  = 0; }
    else                         { near_count = 0; clear_count = 0; }   /* dead band: hold */

    if (!wall && near_count >= WALL_CONFIRM_COUNT) {
      wall = true;  osEventFlagsSet(roverEventsHandle, EVT_WALL_AHEAD);
    } else if (wall && clear_count >= WALL_CONFIRM_COUNT) {
      wall = false; osEventFlagsClear(roverEventsHandle, EVT_WALL_AHEAD);
    }

    osMutexAcquire(statusMutexHandle, osWaitForever);
    g_status.dist_cm = cm;
    osMutexRelease(statusMutexHandle);

    next += US_PERIOD_MS;
    osDelayUntil(next);
  }
  /* USER CODE END StartUltrasonicTask */
}

/* USER CODE BEGIN Header_StartFeedbackTask */
/* ======================================================================= */
/*  P1  Feedback: RGB LED, buzzer tune, LD2 heartbeat, debug print         */
/* ======================================================================= */
/**
* @brief Function implementing the feedbackTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartFeedbackTask */
void StartFeedbackTask(void *argument)
{
  /* USER CODE BEGIN StartFeedbackTask */
  (void)argument;
  /* test build (ROVER_MODE 1..6): only testTask runs, this task ends itself */
  if (ROVER_MODE != 0) { osThreadExit(); }

  /* the driving tune (8-note loop, 0 Hz = rest) */
  static const Note_t kDriveTune[] = {
    { 523, 140 }, { 0, 30 }, { 659, 140 }, { 0, 30 },
    { 784, 140 }, { 0, 30 }, { 1047, 220 }, { 0, 120 },
    { 784, 140 }, { 0, 30 }, { 659, 140 }, { 0, 30 },
    { 587, 140 }, { 0, 30 }, { 523, 220 }, { 0, 300 },
  };
  const uint8_t tune_len = (uint8_t)(sizeof kDriveTune / sizeof kDriveTune[0]);
  static const char steer_ch[] = { 'C', 'L', 'R' };

  uint32_t t = 0, note_left_ms = 0, last_print = 0;
  uint8_t  note = 0;
  RoverState_t prev = ST_STOP;
  RoverStatus_t s;

  printf("\r\n=== Gesture Rover: FreeRTOS app running ===\r\n");

  for (;;) {
    Status_Get(&s);

    /* ---- LED ---- */
    switch (s.state) {
      case ST_STOP:    Rgb_Set(((t / 250u) & 1u) ? RGB_RED : RGB_OFF); break;   /* blinking red */
      case ST_NEUTRAL: Rgb_Set(RGB_BLUE);   break;
      case ST_FORWARD: Rgb_Set(RGB_GREEN);  break;
      case ST_REVERSE: Rgb_Set(RGB_YELLOW); break;
      case ST_WALL:    Rgb_Set(RGB_RED);    break;
    }

    /* ---- buzzer ---- */
    if (s.state != prev) { note = 0; note_left_ms = 0; }
    if (s.state == ST_FORWARD || s.state == ST_REVERSE) {
      if (note_left_ms == 0) {
        Buzzer_Tone(kDriveTune[note].freq);
        note_left_ms = kDriveTune[note].ms;
        note = (uint8_t)((note + 1u) % tune_len);
      }
    } else if (s.state == ST_WALL) {
      Buzzer_Tone(((t / 100u) & 1u) ? 2500 : 0);          /* fast warning beep */
    } else {
      Buzzer_Tone(0);
    }
    note_left_ms = (note_left_ms > FEEDBACK_PERIOD_MS) ? note_left_ms - FEEDBACK_PERIOD_MS : 0;
    prev = s.state;

    /* ---- heartbeat + debug print ---- */
    if (t - last_print >= DEBUG_PRINT_PERIOD_MS) {
      last_print = t;
      Led2_Toggle();
      printf("state=%-7s steer=%c dist=%3ucm link=%u ok=%lu bad=%lu\r\n",
             State_Name(s.state), steer_ch[s.steer % 3u], (unsigned)s.dist_cm,
             (unsigned)s.link_ok, (unsigned long)s.frames_ok, (unsigned long)s.frames_bad);
    }

    t += FEEDBACK_PERIOD_MS;
    osDelay(FEEDBACK_PERIOD_MS);
  }
  /* USER CODE END StartFeedbackTask */
}

/* USER CODE BEGIN Header_StartTestTask */
/* ---- TEST: task that runs the selected test --------------------------- */
/**
* @brief Function implementing the testTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTestTask */
void StartTestTask(void *argument)
{
  /* USER CODE BEGIN StartTestTask */
  (void)argument;
  /* final app (ROVER_MODE 0): no test to run, this task ends itself */
  if (ROVER_MODE == 0) { osThreadExit(); }

  RoverTest_Run(ROVER_MODE);
  for (;;) { osDelay(1000); }
  /* USER CODE END StartTestTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ======================================================================= */
/* printf -> USART2 -> ST-LINK virtual COM port (115200 8N1)               */
/* (overrides the weak _write in syscalls.c)                               */
/* ======================================================================= */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(&DEBUG_UART, (uint8_t *)ptr, (uint16_t)len, 100);
  return len;
}

/* ======================================================================= */
/*                              DRIVERS                                    */
/* ======================================================================= */

/* Start PWM, input capture and UART RX; put every output in a safe state */
static void HW_Init(void)
{
  /* buzzer timer: buffer ARR so changing the note never glitches */
  BUZZER_TIM.Instance->CR1 |= TIM_CR1_ARPE;

  HAL_TIM_PWM_Start(&MOTOR_TIM,  MOTOR_TIM_CH);
  HAL_TIM_PWM_Start(&SERVO_TIM,  SERVO_TIM_CH);
  HAL_TIM_PWM_Start(&BUZZER_TIM, BUZZER_TIM_CH);
  HAL_TIM_IC_Start_IT(&ECHO_TIM, ECHO_TIM_CH);   /* also starts the 1 MHz counter */

  Motor_Coast();
  Servo_Steer(STEER_CENTER);
  Buzzer_Tone(0);
  Rgb_Set(RGB_OFF);
  HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_RESET);

  EspLink_StartRx();
}

/* ---- Motor: L298N channel A --------------------------------------------
 * IN1=1 IN2=0 -> forward, IN1=0 IN2=1 -> reverse, ENA = PWM speed          */
static void Motor_Coast(void)
{
  __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR_TIM_CH, 0);
  HAL_GPIO_WritePin(MOTOR_IN1_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_IN2_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
}

static void Motor_Set(Dir_t dir, uint8_t duty_pct)
{
  if (dir == DIR_NEUTRAL || duty_pct == 0) { Motor_Coast(); return; }
  if (duty_pct > 100) duty_pct = 100;

#if MOTOR_SWAP_DIRECTION
  dir = (dir == DIR_FORWARD) ? DIR_REVERSE : DIR_FORWARD;
#endif

  if (dir == DIR_FORWARD) {
    HAL_GPIO_WritePin(MOTOR_IN1_PORT, MOTOR_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_IN2_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
  } else {
    HAL_GPIO_WritePin(MOTOR_IN1_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_IN2_PORT, MOTOR_IN2_PIN, GPIO_PIN_SET);
  }
  uint32_t ccr = ((uint32_t)MOTOR_PWM_MAX + 1u) * duty_pct / 100u;
  __HAL_TIM_SET_COMPARE(&MOTOR_TIM, MOTOR_TIM_CH, ccr);
}

/* ---- Servo: 50 Hz, pulse width in us (TIM3 tick = 1 us) ---------------- */
static void Servo_SetPulseUs(uint16_t pulse_us)
{
  if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
  if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
  __HAL_TIM_SET_COMPARE(&SERVO_TIM, SERVO_TIM_CH, pulse_us);
}

static void Servo_Steer(Steer_t steer)
{
  switch (steer) {
    case STEER_LEFT:  Servo_SetPulseUs(SERVO_LEFT_US);   break;
    case STEER_RIGHT: Servo_SetPulseUs(SERVO_RIGHT_US);  break;
    default:          Servo_SetPulseUs(SERVO_CENTER_US); break;
  }
}

/* ---- Buzzer: passive KY-006, f = 1 MHz / (ARR + 1), 50 % duty ---------- */
static void Buzzer_Tone(uint16_t freq_hz)
{
  if (freq_hz < 50u) {                                  /* silence */
    __HAL_TIM_SET_COMPARE(&BUZZER_TIM, BUZZER_TIM_CH, 0);
    return;
  }
  uint32_t arr = BUZZER_TICK_HZ / freq_hz - 1u;
  __HAL_TIM_SET_AUTORELOAD(&BUZZER_TIM, arr);
  __HAL_TIM_SET_COMPARE(&BUZZER_TIM, BUZZER_TIM_CH, arr / 2u);
  if (__HAL_TIM_GET_COUNTER(&BUZZER_TIM) > arr) {
    __HAL_TIM_SET_COUNTER(&BUZZER_TIM, 0);            /* never let the 32-bit TIM2 run away */
  }
}

/* ---- RGB LED (3 GPIOs -> 8 colours) + LD2 ------------------------------ */
static void rgb_pin(GPIO_TypeDef *port, uint16_t pin, bool on)
{
#if RGB_ACTIVE_LOW
  on = !on;
#endif
  HAL_GPIO_WritePin(port, pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Rgb_Set(RgbColor_t colour)
{
  rgb_pin(LED_R_PORT, LED_R_PIN, (colour & 1u) != 0);
  rgb_pin(LED_G_PORT, LED_G_PIN, (colour & 2u) != 0);
  rgb_pin(LED_B_PORT, LED_B_PIN, (colour & 4u) != 0);
}

static void Led2_Toggle(void)
{
  HAL_GPIO_TogglePin(LD2_PORT, LD2_PIN);
}

/* ---- HC-SR04 -----------------------------------------------------------
 * TIM4_CH1 captures the rising edge, then flips to falling edge;
 * the difference is the echo width in us. distance_cm = us / 58.           */
static void Delay_us(uint16_t us)
{
  uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&ECHO_TIM);
  while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&ECHO_TIM) - start) < us) { }
}

static void Ultrasonic_Trigger(void)
{
  /* re-arm the edge detector in case the last echo never finished */
  taskENTER_CRITICAL();
  s_waiting_falling = 0;
  __HAL_TIM_SET_CAPTUREPOLARITY(&ECHO_TIM, ECHO_TIM_CH, TIM_INPUTCHANNELPOLARITY_RISING);
  taskEXIT_CRITICAL();

  HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_SET);
  Delay_us(12);                                         /* HC-SR04 needs >= 10 us */
  HAL_GPIO_WritePin(US_TRIG_PORT, US_TRIG_PIN, GPIO_PIN_RESET);
}

/* ---- ESP32 UART link: one byte at a time by interrupt ------------------ */
static void EspLink_StartRx(void)
{
  HAL_UART_Receive_IT(&ESP_UART, &s_rx_byte, 1);
}

static void EspLink_Send(const uint8_t *data, uint16_t len)
{
  HAL_UART_Transmit(&ESP_UART, (uint8_t *)data, len, 20);
}

/* ======================================================================= */
/*        HAL INTERRUPT CALLBACKS (override the weak ones in the HAL)      */
/*   Both IRQs call RTOS functions -> NVIC preemption priority must be >= 5 */
/* ======================================================================= */

/* TIM4 CH1 input capture: echo rising edge, then falling edge */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != ECHO_TIM.Instance || htim->Channel != ECHO_TIM_ACTIVE_CH) return;

  uint16_t now = (uint16_t)HAL_TIM_ReadCapturedValue(htim, ECHO_TIM_CH);
  if (!s_waiting_falling) {
    s_rise_time = now;
    s_waiting_falling = 1;
    __HAL_TIM_SET_CAPTUREPOLARITY(htim, ECHO_TIM_CH, TIM_INPUTCHANNELPOLARITY_FALLING);
  } else {
    uint16_t width = (uint16_t)(now - s_rise_time);    /* 16-bit maths handles wrap */
    s_waiting_falling = 0;
    __HAL_TIM_SET_CAPTUREPOLARITY(htim, ECHO_TIM_CH, TIM_INPUTCHANNELPOLARITY_RISING);
    g_echo_width_us = width;
    if (echoSemHandle != NULL) {
      osSemaphoreRelease(echoSemHandle);                      /* wakes the Ultrasonic task */
    }
  }
}

/* USART1 byte received: push it to the byte queue and re-arm */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == ESP_UART.Instance) {
    if (uartByteQueueHandle != NULL) {
      osMessageQueuePut(uartByteQueueHandle, &s_rx_byte, 0, 0);  /* timeout 0 = ISR safe */
    }
    HAL_UART_Receive_IT(&ESP_UART, &s_rx_byte, 1);
  }
}

/* USART1 noise / overrun: clear the flags and keep listening */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == ESP_UART.Instance) {
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF | UART_CLEAR_PEF);
    HAL_UART_Receive_IT(&ESP_UART, &s_rx_byte, 1);
  }
}

/* ======================================================================= */
/*              INIT  (called at the end of MX_FREERTOS_Init)              */
/* ======================================================================= */
void RoverApp_Init(void)
{
  /* 1. shared status and a safe first setpoint
        (the queues, mailbox, semaphore, mutex and event flags were created by
         CubeMX code in MX_FREERTOS_Init, just before this call) */
  memset(&g_status, 0, sizeof g_status);
  g_status.state   = ST_STOP;
  g_status.dist_cm = US_NO_ECHO_CM;

  Setpoint_t safe = { DIR_NEUTRAL, STEER_CENTER, 0 };
  xQueueOverwrite((QueueHandle_t)setpointMailboxHandle, &safe);

  /* 2. hardware (starts PWM, input capture and UART RX interrupts) */
  HW_Init();

  /* 3. tasks: created by CubeMX code in MX_FREERTOS_Init. In a test build
        (ROVER_MODE 1..6) the five rover tasks end themselves and testTask runs. */
}

/* ======================================================================= */
/*        Frame parser: start byte + checksum, resyncs after garbage       */
/*        [0xAA] [dir 0..2] [steer 0..2] [seq] [dir ^ steer ^ seq]         */
/* ======================================================================= */
static bool Link_ParseByte(uint8_t byte, Command_t *out)
{
  static uint8_t buf[FRAME_LEN];
  static uint8_t idx = 0;

  if (idx == 0 && byte != FRAME_START_BYTE) return false;   /* hunt for start */
  buf[idx++] = byte;
  if (idx < FRAME_LEN) return false;
  idx = 0;

  uint8_t chk = (uint8_t)(buf[1] ^ buf[2] ^ buf[3]);
  if (chk == buf[4] && buf[1] <= DIR_REVERSE && buf[2] <= STEER_RIGHT) {
    out->dir   = buf[1];
    out->steer = buf[2];
    out->seq   = buf[3];
    g_frames_ok++;
    return true;
  }

  /* bad frame: if a start byte is hiding inside, restart from there */
  g_frames_bad++;
  for (uint8_t k = 1; k < FRAME_LEN; k++) {
    if (buf[k] == FRAME_START_BYTE) {
      uint8_t n = (uint8_t)(FRAME_LEN - k);
      memmove(buf, &buf[k], n);
      idx = n;
      break;
    }
  }
  return false;
}

/* ======================================================================= */
/*                     Shared status (under the mutex)                     */
/* ======================================================================= */
static void Status_Get(RoverStatus_t *copy)
{
  osMutexAcquire(statusMutexHandle, osWaitForever);
  *copy = g_status;
  osMutexRelease(statusMutexHandle);
}

static const char *State_Name(RoverState_t s)
{
  static const char *names[] = { "STOP", "NEUTRAL", "FORWARD", "REVERSE", "WALL" };
  return (s <= ST_WALL) ? names[s] : "?";
}


/* ####################################################################### */
/* ####################################################################### */
/* ###                                                                 ### */
/* ###       >>> TEST CODE BEGIN  -  HARDWARE TESTS (ROVER_MODE 1..6)  ### */
/* ###                                                                 ### */
/* ###   Everything from here down to "TEST CODE END" is ONLY for      ### */
/* ###   bench-testing the hardware. It does NOT run in the final      ### */
/* ###   rover (ROVER_MODE 0).                                         ### */
/* ###                                                                 ### */
/* ####################################################################### */
/* ####################################################################### */


/* ---- TEST 1 (ROVER_MODE 1): board alive -------------------------------- */
static void test1_alive(void)
{
  printf("\r\n[TEST 1] Board alive. LD2 should blink twice a second.\r\n");
  for (uint32_t n = 0;; n++) {
    Led2_Toggle();
    printf("hello from the Nucleo, tick=%lu ms, count=%lu\r\n",
           (unsigned long)osKernelGetTickCount(), (unsigned long)n);
    osDelay(500);
  }
}

/* ---- TEST 2 (ROVER_MODE 2): RGB LED colours + buzzer scale ------------ */
static void test2_led_buzzer(void)
{
  static const struct { RgbColor_t c; const char *name; } colours[] = {
    { RGB_RED, "RED" }, { RGB_GREEN, "GREEN" }, { RGB_BLUE, "BLUE" },
    { RGB_YELLOW, "YELLOW" }, { RGB_CYAN, "CYAN" }, { RGB_MAGENTA, "MAGENTA" },
    { RGB_WHITE, "WHITE" }, { RGB_OFF, "OFF" },
  };
  static const uint16_t scale[] = { 262, 294, 330, 349, 392, 440, 494, 523 };

  printf("\r\n[TEST 2] RGB LED colours, then buzzer scale.\r\n");
  for (;;) {
    for (unsigned i = 0; i < sizeof colours / sizeof colours[0]; i++) {
      printf("LED -> %s\r\n", colours[i].name);
      Rgb_Set(colours[i].c);
      osDelay(700);
    }
    for (unsigned i = 0; i < sizeof scale / sizeof scale[0]; i++) {
      printf("buzzer -> %u Hz\r\n", (unsigned)scale[i]);
      Buzzer_Tone(scale[i]);
      osDelay(300);
    }
    Buzzer_Tone(0);
    osDelay(1000);
  }
}

/* ---- TEST 3 (ROVER_MODE 3): steering servo ---------------------------- */
static void test3_servo(void)
{
  printf("\r\n[TEST 3] Steering servo. Edit SERVO_*_US (USER CODE PD) until\r\n"
         "         CENTRE is straight and LEFT/RIGHT do not hit the end stops.\r\n");
  for (;;) {
    printf("CENTRE %u us\r\n", SERVO_CENTER_US); Servo_Steer(STEER_CENTER); osDelay(2000);
    printf("LEFT   %u us\r\n", SERVO_LEFT_US);   Servo_Steer(STEER_LEFT);   osDelay(2000);
    printf("CENTRE %u us\r\n", SERVO_CENTER_US); Servo_Steer(STEER_CENTER); osDelay(2000);
    printf("RIGHT  %u us\r\n", SERVO_RIGHT_US);  Servo_Steer(STEER_RIGHT);  osDelay(2000);
  }
}

/* ---- TEST 4 (ROVER_MODE 4): rear motor - WHEELS UP! ------------------- */
static void test4_motor(void)
{
  static const uint8_t duties[] = { 40, 70, 100 };
  printf("\r\n[TEST 4] Rear motor. KEEP THE WHEELS OFF THE TABLE!\r\n");
  osDelay(3000);
  for (;;) {
    for (unsigned i = 0; i < sizeof duties; i++) {
      printf("FORWARD %u %%\r\n", (unsigned)duties[i]); Motor_Set(DIR_FORWARD, duties[i]); osDelay(2000);
      printf("coast\r\n");                               Motor_Coast();                      osDelay(1000);
      printf("REVERSE %u %%\r\n", (unsigned)duties[i]); Motor_Set(DIR_REVERSE, duties[i]); osDelay(2000);
      printf("coast\r\n");                               Motor_Coast();                      osDelay(1000);
    }
  }
}

/* ---- TEST 5 (ROVER_MODE 5): ultrasonic distance ----------------------- */
static void test5_ultrasonic(void)
{
  printf("\r\n[TEST 5] Ultrasonic. Move your hand in front of the sensor.\r\n"
         "         LED: RED closer than %u cm, GREEN otherwise.\r\n", WALL_STOP_CM);
  for (;;) {
    osSemaphoreAcquire(echoSemHandle, 0);
    Ultrasonic_Trigger();
    if (osSemaphoreAcquire(echoSemHandle, US_ECHO_TIMEOUT_MS) == osOK) {
      uint16_t us = g_echo_width_us;
      uint16_t cm = (uint16_t)(us / 58u);
      printf("echo %5u us -> %3u cm\r\n", (unsigned)us, (unsigned)cm);
      Rgb_Set(cm < WALL_STOP_CM ? RGB_RED : RGB_GREEN);
    } else {
      printf("no echo (nothing in range, or check TRIG/ECHO wiring)\r\n");
      Rgb_Set(RGB_BLUE);
    }
    osDelay(200);
  }
}

/* ---- TEST 6 (ROVER_MODE 6): UART link from the rover ESP32 ------------ */
static void test6_uart_link(void)
{
  static const char *dir_name[]   = { "NEUTRAL", "FORWARD", "REVERSE" };
  static const char *steer_name[] = { "CENTRE", "LEFT", "RIGHT" };
  uint32_t last_any = osKernelGetTickCount();

  printf("\r\n[TEST 6] Waiting for frames from the rover ESP32 on USART1 (D2 = RX).\r\n");
  for (;;) {
    uint8_t b;
    Command_t c;
    if (osMessageQueueGet(uartByteQueueHandle, &b, NULL, 1000) == osOK) {
      last_any = osKernelGetTickCount();
      if (Link_ParseByte(b, &c)) {
        printf("frame OK seq=%3u dir=%-7s steer=%-6s (good=%lu bad=%lu)\r\n",
               (unsigned)c.seq, dir_name[c.dir], steer_name[c.steer],
               (unsigned long)g_frames_ok, (unsigned long)g_frames_bad);
        Rgb_Set(RGB_GREEN);
        char ack[16];
        int n = snprintf(ack, sizeof ack, "ACK %u\n", (unsigned)c.seq);   /* reply to the ESP32 */
        EspLink_Send((const uint8_t *)ack, (uint16_t)n);
      }
    } else if (osKernelGetTickCount() - last_any > 1000) {
      printf("...no bytes. Check ESP32 TX2 (GPIO17) -> D2 (PA10) and common GND.\r\n");
      Rgb_Set(RGB_RED);
    }
  }
}

/* ---- TEST: picks which test to run from ROVER_MODE -------------------- */
static void RoverTest_Run(int test_id)
{
  switch (test_id) {
    case 1: test1_alive();       break;
    case 2: test2_led_buzzer();  break;
    case 3: test3_servo();       break;
    case 4: test4_motor();       break;
    case 5: test5_ultrasonic();  break;
    case 6: test6_uart_link();   break;
    default: printf("Unknown ROVER_MODE %d\r\n", test_id); break;
  }
}

/* ####################################################################### */
/* ###        <<< TEST CODE END  -  HARDWARE TESTS (ROVER_MODE 1..6)   ### */
/* ####################################################################### */

/* USER CODE END Application */

