/*
 * F1_glove_final.ino : Gesture Rover GLOVE firmware (ACEBOTT QD023, ESP32)
 * COE 411 Group 5
 *
 * Reads   : 5 finger potentiometers (ADC) + MPU6050 roll (I2C)
 * Decides : direction from fingers, steering from wrist roll
 * Sends   : one 5-byte ESP-NOW packet every 50 ms (20 Hz), ALWAYS, even in
 *           neutral, so the rover knows the link is alive.
 *
 * Gesture table (from the project slides)
 *   index straight, middle bent              -> FORWARD (thumb can be in or out)
 *   index + middle straight, thumb bent      -> REVERSE
 *   thumb + index + middle straight          -> NEUTRAL
 *   any other hand shape (open hand, fist)   -> NEUTRAL
 *   roll left / right                        -> STEER LEFT / RIGHT (any direction)
 * Ring and pinky have leeway: one of them may lift without changing the gesture.
 * If BOTH are straight the hand counts as open, which is always NEUTRAL.
 *
 * Start-up calibration (status LED on GPIO17):
 *   fast blink  -> hold your hand OPEN and FLAT (fingers straight), 3 s
 *   slow blink  -> make a FIST, 3 s
 *   LED solid 1 s -> done. Press K1 (GPIO23) at any time to recalibrate.
 *
 * Board: "ESP32 Dev Module". No extra libraries.
 */
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Wire.h>
#include <math.h>

/* ======================= SETTINGS YOU MAY CHANGE ======================= */
// MAC of the rover's NodeMCU (printed by F2_rover_bridge_nodemcu).
// The old test board was {0xA4, 0xCF, 0x12, 0xFF, 0x25, 0xB5}.
uint8_t ROVER_MAC[6] = {0x8C, 0xAA, 0xB5, 0x0F, 0x52, 0x92};
const uint8_t ESPNOW_CHANNEL = 1;

// Roll axis: set from test E2. 0 = rollX (atan2(ay,az)), 1 = rollY (atan2(-ax,az))
#define ROLL_AXIS 1
// If rolling your hand LEFT shows a POSITIVE angle, change this to -1
#define ROLL_SIGN (-1)

const float STEER_ON_DEG   = 20.0f;   // roll more than this -> turn
const float STEER_OFF_DEG  = 12.0f;   // back inside this -> straight
const int   STEER_CONFIRM  = 2;       // roll must stay past STEER_ON this many samples (x20 ms)
const float EXTENDED_BELOW = 0.45f;   // bend fraction: finger counts as straight
const float BENT_ABOVE     = 0.55f;   // bend fraction: finger counts as bent
const int   GESTURE_CONFIRM = 3;      // same gesture this many samples in a row (x20 ms)
const int   MIN_TRAVEL      = 120;    // ADC counts between open and fist, else use defaults
const uint32_t PRINT_EVERY_MS = 1000; // time between debug lines on the Serial Monitor

/* ======================= GLOVE HARDWARE (QD023) ======================== */
enum { THUMB = 0, INDEX, MIDDLE, RING, PINKY };
const uint8_t FINGER_PIN[5]  = {36, 39, 34, 35, 32};
const char   *FINGER_NAME[5] = {"T", "I", "M", "R", "P"};
const int     LED_PIN  = 17;          // active LOW
const int     K1_PIN   = 23;          // user button, LOW when pressed
const uint8_t MPU_ADDR = 0x68;

/* ======================= PACKET (same in rover bridge) ================= */
typedef struct __attribute__((packed)) {
  uint8_t magic;   // 0x47 ('G')
  uint8_t dir;     // 0 neutral, 1 forward, 2 reverse
  uint8_t steer;   // 0 centre, 1 left, 2 right
  uint8_t seq;     // rolling counter
  uint8_t chk;     // magic ^ dir ^ steer ^ seq
} GlovePacket;
const uint8_t PACKET_MAGIC = 0x47;

enum Dir   { DIR_NEUTRAL = 0, DIR_FORWARD = 1, DIR_REVERSE = 2 };
enum Steer { STEER_CENTER = 0, STEER_LEFT = 1, STEER_RIGHT = 2 };
const char *DIR_NAME[]   = {"NEUTRAL", "FORWARD", "REVERSE"};
const char *STEER_NAME[] = {"CENTRE", "LEFT", "RIGHT"};

/* ======================= STATE ========================================= */
int   openVal[5] = {0, 40, 0, 0, 0};            // defaults if calibration fails
int   fistVal[5] = {600, 750, 540, 950, 830};
bool  extended[5] = {true, true, true, true, true};
float roll = 0, rollZero = 0;
uint8_t steer = STEER_CENTER, dir = DIR_NEUTRAL;

/* ======================= LED =========================================== */
inline void led(bool on) { digitalWrite(LED_PIN, on ? LOW : HIGH); }

/* ======================= MPU6050 ======================================= */
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuInit() {
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00);   // wake
  mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz
  mpuWrite(0x1B, 0x08);   // gyro +-500 dps -> 65.5 LSB per deg/s
  mpuWrite(0x1C, 0x00);   // accel +-2 g
  return true;
}

// returns accel-only roll angle (deg) and gyro rate about the same axis (deg/s)
bool mpuRoll(float &accAngle, float &gyroRate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  float ax = (int16_t)((b[0] << 8) | b[1]);
  float ay = (int16_t)((b[2] << 8) | b[3]);
  float az = (int16_t)((b[4] << 8) | b[5]);
  float gx = (int16_t)((b[8] << 8) | b[9]) / 65.5f;
  float gy = (int16_t)((b[10] << 8) | b[11]) / 65.5f;
  (void)ax; (void)ay; (void)gx; (void)gy;       // only two of these are used
#if ROLL_AXIS == 0
  accAngle = atan2f(ay, az) * 57.2958f;  gyroRate = gx;
#else
  accAngle = atan2f(-ax, az) * 57.2958f; gyroRate = gy;
#endif
  return true;
}

// complementary filter: gyro for speed, accelerometer to stop drift
void updateRoll(float dt) {
  float acc, rate;
  if (!mpuRoll(acc, rate)) return;
  if (fabsf(acc - roll) > 90.0f) { roll = acc; return; }   // jumped across +-180: resync
  roll = 0.95f * (roll + rate * dt) + 0.05f * acc;
}

// roll relative to the flat-hand calibration, wrapped to -180..+180
float relativeRoll() {
  float r = roll - rollZero;
  while (r > 180.0f)  r -= 360.0f;
  while (r < -180.0f) r += 360.0f;
  return ROLL_SIGN * r;
}

/* ======================= FINGERS ======================================= */
int readFinger(int i) {
  long sum = 0;
  for (int k = 0; k < 4; k++) sum += analogRead(FINGER_PIN[i]);
  return (int)(sum / 4);
}

// 0.0 = as open as calibration, 1.0 = as bent as calibration (either polarity)
float bendOf(int i, int raw) {
  float span = (float)(fistVal[i] - openVal[i]);
  if (fabsf(span) < 1.0f) return 0.0f;
  float b = (raw - openVal[i]) / span;
  return b < 0 ? 0 : (b > 1 ? 1 : b);
}

void averageFingers(int out[5], uint32_t ms) {
  long sum[5] = {0};
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    for (int i = 0; i < 5; i++) sum[i] += readFinger(i);
    float acc, rate;
    if (mpuRoll(acc, rate)) roll = acc;
    n++;
    delay(10);
  }
  for (int i = 0; i < 5; i++) out[i] = sum[i] / (n ? n : 1);
}

void blinkFor(uint32_t ms, uint32_t period) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    led(((millis() - t0) / period) % 2 == 0);
    delay(10);
  }
}

void calibrate() {
  int o[5], f[5];
  Serial.println("\nCALIBRATION: hold your hand OPEN and FLAT ...");
  blinkFor(2000, 100);              // fast blink: get ready
  averageFingers(o, 1000);
  rollZero = roll;                  // flat hand = straight wheels
  Serial.println("CALIBRATION: now make a FIST ...");
  blinkFor(2000, 400);              // slow blink: get ready
  averageFingers(f, 1000);
  for (int i = 0; i < 5; i++) {
    if (abs(f[i] - o[i]) >= MIN_TRAVEL) { openVal[i] = o[i]; fistVal[i] = f[i]; }
    else Serial.printf("  WARNING: %s finger moved only %d counts, using defaults\n",
                       FINGER_NAME[i], abs(f[i] - o[i]));
  }
  Serial.print("open: ");   for (int i = 0; i < 5; i++) Serial.printf("%5d", openVal[i]);
  Serial.print("\nfist: "); for (int i = 0; i < 5; i++) Serial.printf("%5d", fistVal[i]);
  Serial.printf("\nroll zero: %.1f deg\n", rollZero);
  led(true); delay(1000); led(false);
}

/* ======================= GESTURE ======================================= */
// Thumb, index and middle decide the gesture. One of ring / pinky may lift
// without changing it, but both straight means an open hand, which is a stop.
uint8_t classify(uint8_t mask) {
  const bool thumb  = mask & (1 << THUMB);
  const bool index  = mask & (1 << INDEX);
  const bool middle = mask & (1 << MIDDLE);
  const bool ring   = mask & (1 << RING);
  const bool pinky  = mask & (1 << PINKY);
  if (ring && pinky)              return DIR_NEUTRAL;   // open hand: always stop
  if (index && !middle)           return DIR_FORWARD;   // 1 finger (thumb in or out)
  if (index && middle && !thumb)  return DIR_REVERSE;   // 2 fingers
  return DIR_NEUTRAL;                                   // 3 fingers, open hand, fist, anything else
}

/* ======================= STEERING ====================================== */
// r = roll in degrees relative to the calibrated flat hand (left is negative).
// A turn starts only after the roll has stayed past STEER_ON_DEG for
// STEER_CONFIRM samples, so a quick wobble never steers. Going back to
// centre is immediate.
void updateSteer(float r) {
  static uint8_t candidate = STEER_CENTER;
  static int     count = 0;

  uint8_t want;
  if (r < -STEER_ON_DEG)             want = STEER_LEFT;
  else if (r > STEER_ON_DEG)         want = STEER_RIGHT;
  else if (fabsf(r) < STEER_OFF_DEG) want = STEER_CENTER;
  else if (steer == STEER_LEFT  && r < 0) want = STEER_LEFT;    // between the two
  else if (steer == STEER_RIGHT && r > 0) want = STEER_RIGHT;   // thresholds: hold
  else                               want = STEER_CENTER;

  if (want == STEER_CENTER || want == steer) {
    steer = want;
    candidate = want;
    count = 0;
    return;
  }
  if (want == candidate) count++;
  else { candidate = want; count = 1; }
  if (count >= STEER_CONFIRM) { steer = want; count = 0; }
}

/* ======================= ESP-NOW ======================================= */
void radioInit() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAILED"); return; }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, ROVER_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("add_peer FAILED, check ROVER_MAC");
}

void sendPacket(uint8_t d, uint8_t s) {
  static uint8_t seq = 0;
  GlovePacket p;
  p.magic = PACKET_MAGIC; p.dir = d; p.steer = s; p.seq = seq++;
  p.chk = p.magic ^ p.dir ^ p.steer ^ p.seq;
  esp_now_send(ROVER_MAC, (uint8_t *)&p, sizeof(p));
}

/* ======================= SETUP / LOOP ================================== */
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT); led(false);
  pinMode(K1_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Serial.println("\n=== Gesture Rover glove ===");
  if (!mpuInit()) Serial.println("MPU6050 not found, steering disabled");
  radioInit();
  calibrate();
}

void loop() {
  static uint32_t lastSample = 0, lastSend = 0, lastPrint = 0;
  static uint8_t  candidate = DIR_NEUTRAL;
  static int      sameCount = 0;
  static int      raw[5];

  if (digitalRead(K1_PIN) == LOW) { delay(50); if (digitalRead(K1_PIN) == LOW) calibrate(); }

  uint32_t now = millis();

  /* ---- sample every 20 ms ---- */
  if (now - lastSample >= 20) {
    float dt = (now - lastSample) / 1000.0f;
    lastSample = now;

    uint8_t mask = 0;
    for (int i = 0; i < 5; i++) {
      raw[i] = readFinger(i);
      float b = bendOf(i, raw[i]);
      if (b < EXTENDED_BELOW)  extended[i] = true;    // hysteresis: between the two
      else if (b > BENT_ABOVE) extended[i] = false;   // thresholds keep the old state
      if (extended[i]) mask |= (1 << i);
    }

    uint8_t g = classify(mask);
    if (g == candidate) { if (sameCount < GESTURE_CONFIRM) sameCount++; }
    else { candidate = g; sameCount = 1; }
    if (sameCount >= GESTURE_CONFIRM) dir = candidate;

    updateRoll(dt > 0.2f ? 0.02f : dt);
    updateSteer(relativeRoll());
  }

  /* ---- send every 50 ms, always ---- */
  if (now - lastSend >= 50) {
    lastSend = now;
    sendPacket(dir, steer);
    if (dir == DIR_NEUTRAL) led((now / 500) % 2);   // slow blink in neutral
    else led(true);                                 // solid while driving
  }

  /* ---- debug line, one every PRINT_EVERY_MS ---- */
  if (now - lastPrint >= PRINT_EVERY_MS) {
    lastPrint = now;
    for (int i = 0; i < 5; i++) Serial.printf("%s:%4d%c ", FINGER_NAME[i], raw[i], extended[i] ? '^' : '_');
    Serial.printf("| roll %6.1f | %-7s %-6s\n", relativeRoll(), DIR_NAME[dir], STEER_NAME[steer]);
  }
}
