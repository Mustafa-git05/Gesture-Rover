/*
 * F2_rover_bridge_nodemcu.ino : Gesture Rover, ROVER radio board (ESP-NOW -> UART bridge)
 * COE 411 Group 5
 *
 * NodeMCU (ESP8266) version of F2_rover_bridge_final.ino from the build guide.
 * Receives the glove's 5-byte ESP-NOW packet, checks it, and forwards it to
 * the STM32 as a 5-byte UART frame:
 *     [0xAA] [dir] [steer] [seq] [dir ^ steer ^ seq]      115200 8N1
 *
 * It makes NO driving decisions. If the glove goes quiet it simply sends
 * nothing, and the STM32 failsafe stops the rover after 300 ms.
 *
 * Wiring (different from the ESP32 version in the guide):
 *     NodeMCU D4 (GPIO2, TX1) -> Nucleo D2 (PA10, USART1_RX)
 *     NodeMCU VIN             <- 5 V rail        NodeMCU GND : common GND
 *   The NodeMCU has no spare UART receive pin, so there is no reply wire
 *   from Nucleo D8. Only Test 6's "ACK n" printout needed that wire.
 *
 * At start-up, and whenever no glove is heard, it prints this board's MAC as
 * a line you can paste straight into F1_glove_final.ino.
 *
 * Board: "NodeMCU 1.0 (ESP-12E Module)". Serial Monitor at 115200 baud.
 * No extra libraries needed.
 */
#include <ESP8266WiFi.h>
#include <espnow.h>

const uint8_t ESPNOW_CHANNEL = 1;
const int     LED_PIN = 16;           // D0, NodeMCU board LED, active LOW: ON while packets arrive

// Optional: accept packets ONLY from your glove. All zeros = accept any glove
// that uses our packet format.
uint8_t GLOVE_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

/* ----- radio packet: MUST be identical to the glove sketch ----- */
typedef struct __attribute__((packed)) {
  uint8_t magic;   // 0x47 ('G')
  uint8_t dir;     // 0 neutral, 1 forward, 2 reverse
  uint8_t steer;   // 0 centre, 1 left, 2 right
  uint8_t seq;     // rolling counter
  uint8_t chk;     // magic ^ dir ^ steer ^ seq
} GlovePacket;
const uint8_t PACKET_MAGIC = 0x47;

/* small ring buffer: the receive callback fills it, loop() empties it */
const uint8_t QUEUE_LEN = 16;
GlovePacket      rxQueue[QUEUE_LEN];
volatile uint8_t qHead = 0, qTail = 0;
volatile uint32_t badPackets = 0;

uint8_t myMac[6];

static bool macAllowed(const uint8_t *mac) {
  static const uint8_t zero[6] = {0};
  if (memcmp(GLOVE_MAC, zero, 6) == 0) return true;
  return memcmp(GLOVE_MAC, mac, 6) == 0;
}

// ESP-NOW receive callback: check the packet and queue it. Keep it short.
void onRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
  if (len != sizeof(GlovePacket) || !macAllowed(mac)) { badPackets++; return; }
  GlovePacket p;
  memcpy(&p, data, sizeof p);
  if (p.magic != PACKET_MAGIC || p.dir > 2 || p.steer > 2 ||
      p.chk != (uint8_t)(p.magic ^ p.dir ^ p.steer ^ p.seq)) { badPackets++; return; }
  uint8_t next = (uint8_t)((qHead + 1) % QUEUE_LEN);
  if (next == qTail) return;                      // queue full: drop this one
  rxQueue[qHead] = p;
  qHead = next;
}

void printMacLine() {
  Serial.printf("uint8_t ROVER_MAC[6] = {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\n",
                myMac[0], myMac[1], myMac[2], myMac[3], myMac[4], myMac[5]);
}

void setup() {
  Serial.begin(115200);                           // USB to the PC
  Serial1.begin(115200);                          // TX only, on D4 (GPIO2), to the STM32
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);                    // LED off

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(ESPNOW_CHANNEL);
  if (esp_now_init() != 0) { Serial.println("ESP-NOW init FAILED"); while (true) delay(1000); }
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);      // receiver
  esp_now_register_recv_cb(onRecv);

  WiFi.macAddress(myMac);
  Serial.println("\n=== Rover bridge (NodeMCU) ready ===");
  Serial.printf("Wi-Fi channel: %d\n", wifi_get_channel());
  Serial.println("Paste this line into F1_glove_final.ino:");
  printMacLine();
}

void loop() {
  static const char *D[] = {"NEU", "FWD", "REV"}, *S[] = {"C", "L", "R"};
  static uint32_t lastRx = 0, lastStat = 0, count = 0, lost = 0;
  static int lastSeq = -1;
  static bool everHeard = false;
  static GlovePacket last = {};

  while (qTail != qHead) {
    GlovePacket p = rxQueue[qTail];
    qTail = (uint8_t)((qTail + 1) % QUEUE_LEN);
    uint8_t frame[5] = {0xAA, p.dir, p.steer, p.seq, (uint8_t)(p.dir ^ p.steer ^ p.seq)};
    Serial1.write(frame, 5);                      // -> STM32
    if (lastSeq >= 0) lost += (uint8_t)(p.seq - lastSeq - 1);
    lastSeq = p.seq;
    last = p; count++; lastRx = millis(); everHeard = true;
  }

  bool linkUp = everHeard && (millis() - lastRx) < 300;
  digitalWrite(LED_PIN, linkUp ? LOW : HIGH);

  if (millis() - lastStat >= 1000) {              // one status line per second
    lastStat = millis();
    if (everHeard && millis() - lastRx < 1000) {
      Serial.printf("rx %2lu pkt/s  lost %lu  bad %lu | last: %s %s seq %u\n",
                    (unsigned long)count, (unsigned long)lost, (unsigned long)badPackets,
                    D[last.dir], S[last.steer], last.seq);
    } else {
      Serial.print("no packets from the glove (rover will STOP). My MAC line: ");
      printMacLine();
    }
    count = 0;
  }
  delay(1);
}
