<h1 align="center">Gesture Rover</h1>

<p align="center">
  <b>A small rover you drive with one hand, using a sensor glove.</b><br>
  STM32 | FreeRTOS | ESP32 | ESP-NOW | C / C++
</p>

<p align="center">
  <img src="images/banner.svg" alt="Animation of a gloved hand driving the rover forward, the rover stopping at a wall, then reversing away" width="100%">
</p>

---

Point one finger and the rover drives forward. Two fingers, and it backs up. Roll your wrist and it steers. There is no controller to hold, and the rover stops itself at walls or if it loses the glove's signal.

## See it drive

<table>
  <tr>
    <td align="center" width="50%"><img src="images/clip_forward.webp" alt="The rover driving forward" width="100%"><br><b>Forward:</b> one finger</td>
    <td align="center" width="50%"><img src="images/clip_reverse.webp" alt="The rover driving backward" width="100%"><br><b>Reverse:</b> two fingers</td>
  </tr>
  <tr>
    <td align="center"><img src="images/clip_steering.webp" alt="The rover turning as the wrist rolls" width="100%"><br><b>Steering:</b> roll the wrist</td>
    <td align="center"><img src="images/clip_wall.webp" alt="The rover stopping at a wall and its light turning red" width="100%"><br><b>Wall ahead:</b> it stops and turns red</td>
  </tr>
</table>

## What it does

- **Reads your hand** with a sensor on each finger and a motion sensor on the back of the hand.
- **Drives wirelessly.** The glove's ESP32 sends a command 20 times a second using ESP-NOW communication. No router or phone needed.
- **Stops at walls.** If something is closer than 20 cm, it refuses to go forward until the way is clear past 28 cm. You can still steer and reverse out.
- **Stops if the signal drops.** After 300 ms without a command, it stops and straightens its wheels.
- **Shows what it's doing** with a colour light, a driving tune and a warning beep.

## Controls

<p align="center">
  <img src="images/gesture_drive_demo.webp" alt="Animation of each hand gesture and how the rover moves" width="100%">
</p>

| Your hand | Rover | Light |
|---|---|---|
| Index finger up, middle finger down | Drives forward and plays a tune | Green |
| Index and middle fingers up, thumb in | Drives backward and plays a tune | Yellow |
| Open hand, fist or any other shape | Neutral, the motor is off | Blue |
| Wrist rolled more than 20° | Front wheels turn that way | No change |
| *Forward, but there's a wall* | Won't go forward and beeps | Solid red |
| *Glove off or out of range* | Stops | Blinking red |

![Gesture cheat sheet showing the hand shape for each command](images/gesture_cheatsheet.png)

## How it works

Three boards share the job. The glove's ESP32 reads your hand and sends commands using ESP-NOW communication. A NodeMCU (ESP8266) on the rover receives them and passes them to the STM32, which makes every driving decision.

![Animation of commands travelling from the glove to the NodeMCU and on to the STM32](images/glove_to_nodemcu.webp)

![Block diagram of the glove and the rover](images/block_diagram.png)

### On the glove

The ESP32 reads all five fingers and the wrist angle every 20 ms.

- **Fingers:** a hand shape only counts after 3 matching readings in a row, so passing through another shape doesn't trigger it.
- **Wrist:** the gyroscope gives a fast response and the accelerometer keeps it from drifting. Turning starts past 20° and ends inside 12°, so the wheels don't flicker when your hand is near the limit.
- **ESP-NOW communication:** the ESP32 sends a command every 50 ms, even in neutral. If the commands stop, the rover knows it has lost the glove.

![Glove software, from the sensors to the ESP-NOW packet](images/glove_software.png)

### On the rover

The STM32 chooses one of five states each time a command arrives, or every 50 ms if none does.

![State diagram showing what the rover does with each command](images/state_machine.png)

It runs five FreeRTOS tasks, with the most urgent work first:

| Task | Priority | Job |
|---|---|---|
| `uartRxTask` | High | Rebuilds each command from incoming bytes and checks it |
| `controlTask` | Above normal | Picks the state, and checks for walls and a lost signal |
| `motorTask` | Normal | Drives the motor and steering every 20 ms |
| `ultrasonicTask` | Below normal | Measures the distance ahead every 60 ms |
| `feedbackTask` | Low | Runs the light and buzzer |

![FreeRTOS tasks and how they pass data to each other](images/freertos_tasks.png)

Before switching between forward and reverse, the motor coasts for 150 ms to protect the gearbox.

<details>
<summary><b>Full flowchart: one command, from the hand to the wheels</b></summary>
<br>

![Flowchart of one command across the glove, the bridge and the rover](images/flowchart.png)

</details>

### The messages

Both links use 5-byte messages with a checksum, so damaged ones are thrown away.

| Link | Byte 0 | Byte 1 | Byte 2 | Byte 3 | Byte 4 |
|---|---|---|---|---|---|
| Glove to bridge (ESP-NOW) | `0x47` | direction | steering | counter | checksum |
| Bridge to STM32 (UART, 115200) | `0xAA` | direction | steering | counter | checksum |

Direction is `0` neutral, `1` forward or `2` reverse. Steering is `0` centre, `1` left or `2` right.

## Hardware

<table>
  <tr>
    <td align="center" width="50%"><img src="images/rover_side.jpg" alt="The rover from the side, showing its boards and blue wheels" width="100%"><br><b>Side:</b> Nucleo, motor driver and breadboard</td>
    <td align="center" width="50%"><img src="images/rover_top.jpg" alt="The rover from above" width="100%"><br><b>Top:</b> distance sensor at the front, Nucleo and motor driver at the back</td>
  </tr>
  <tr>
    <td align="center" width="50%"><img src="images/rover_front.jpg" alt="The front of the rover with its light, distance sensor and rubber duck" width="100%"><br><b>Front:</b> light, distance sensor and co-pilot</td>
    <td align="center" width="50%"><img src="images/glove_top.jpg" alt="The sensor glove from above" width="100%"><br><b>Glove:</b> a sensor linked to each finger</td>
  </tr>
</table>

| Part | Used for |
|---|---|
| ACEBOTT QD023 glove | Five finger sensors, MPU6050 motion sensor and an ESP32 |
| NodeMCU (ESP8266) | Receives the glove's commands on the rover |
| NUCLEO-L476RG (STM32) | Runs the rover |
| L298N and DC motor | Rear-wheel drive |
| MG996R servo | Front-wheel steering |
| HC-SR04 | Measures the distance ahead |
| RGB LED and KY-006 buzzer | Light and sound |
| USB power bank | Powers the Nucleo, which powers the servo, the distance sensor and the L298N's logic |
| 4 AA batteries | Power the motor and the NodeMCU |

### Wiring

![Circuit diagram of the rover](images/rover_circuit.png)

The ultrasonic sensor's echo pin outputs 5 V, so two resistors bring it down to about 3.3 V for the STM32.

| Function | STM32 pin | Nucleo header | Peripheral |
|---|---|---|---|
| Motor speed | PA8 | D7 | TIM1_CH1 |
| Motor direction | PB5, PB4 | D4, D5 | GPIO |
| Steering servo | PC7 | D9 | TIM3_CH2 |
| Buzzer | PB10 | D6 | TIM2_CH3 |
| Ultrasonic trigger | PA7 | D11 | GPIO |
| Ultrasonic echo | PB6 | D10 | TIM4_CH1 |
| Light (red, green, blue) | PA4, PA1, PA0 | A2, A1, A0 | GPIO |
| Commands from the NodeMCU | PA10 | D2 | USART1_RX |

<details>
<summary><b>Glove circuit</b></summary>
<br>

The glove comes already wired. This shows which ESP32 pins its sensors use.

![Circuit diagram of the glove](images/glove_circuit.png)

</details>

## Build your own

You need [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) and the [Arduino IDE](https://www.arduino.cc/en/software) with the ESP32 and ESP8266 board packages. No extra Arduino libraries are needed.

1. **Upload the bridge.** Open `F2_rover_bridge_nodemcu.ino`, choose the board **NodeMCU 1.0 (ESP-12E Module)** and upload. Keep the D4 wire unplugged while uploading.
2. **Copy its address.** Open the Serial Monitor at 115200 baud. Copy the part that starts with `uint8_t ROVER_MAC[6]`, up to the semicolon.
3. **Upload the glove.** Open `F1_glove_final.ino`, replace its `ROVER_MAC` line with yours, choose **ESP32 Dev Module** and upload.
4. **Flash the rover.** In STM32CubeIDE, go to **File > Import > Existing Projects into Workspace**, pick this folder, then build and run it on the Nucleo.

### Before you drive

The glove calibrates each time you switch it on. Watch its light:

1. **Fast blinking:** hold your hand open and flat.
2. **Slow blinking:** make a fist.
3. **Solid for a second:** you're ready to drive.

Press **K1** on the glove to calibrate again at any time. The glove sends nothing while it calibrates, so the rover stops until it's done.

### Testing one part at a time

Change `ROVER_MODE` at the top of [`freertos.c`](Core/Src/freertos.c) to test each part before running the full rover. Results print over USB at 115200 baud.

| Mode | What it tests |
|---|---|
| `0` | Nothing, this runs the full rover |
| `1` | The board is alive |
| `2` | Light and buzzer |
| `3` | Steering |
| `4` | Motor (lift the wheels off the ground first) |
| `5` | Distance sensor |
| `6` | Link from the NodeMCU |

## Files

| Path | Contents |
|---|---|
| `Core/Src/freertos.c` | The rover's tasks, drivers and tests |
| `Core/` | The rest of the STM32 setup code |
| `ESP_Arduino_code/F1_glove_final/` | Glove code |
| `ESP_Arduino_code/F2_rover_bridge_nodemcu/` | Bridge code |
| `test2.ioc` | STM32CubeMX pin and clock setup |
| `Drivers/`, `Middlewares/` | ST and FreeRTOS libraries |
| `images/` | Pictures and animations used here |

## Team

| Name | Email |
|---|---|
| Mustafa Al-Abdullah | [b00098830@aus.edu](mailto:b00098830@aus.edu) |
| Raghav Arya | [b00101969@aus.edu](mailto:b00101969@aus.edu) |
| Sameer Ahmed | [b00099777@aus.edu](mailto:b00099777@aus.edu) |
