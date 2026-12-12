// Listening side of the radio link. flash on the flight controller esp, power up beacon.ino (the controller) nearby.
// catches the "CUDRONE7" packets. prints the 8 channels 10 times a second,
// and once a second: packets/s, how many got lost, the longest silence between two packets, and how loud (rssi).
//
// channels, standard rc 1000-2000 (see beacon.ino): ch0 throttle, ch1 roll, ch2 pitch, ch3 yaw, ch4 arm, ch5 button, ch6-7 spare
// printed as 0 to 1 so it reads the same as the transmitter's screen
// pass: ~1000/s, lost ~0-2%, worst gap a few ms, rssi around -30 to -70. move a stick, its number moves.
// worst gap is the one that matters for flying: it's the longest the drone went without a fresh command.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int CHANNEL = 11; // same as beacon.ino

struct __attribute__((packed)) Packet { // has to match beacon.ino byte for byte
  char tag[8];
  uint32_t count;
  uint16_t ch[8];
};

// the radio hands packets over in its own task, these carry them to loop()
volatile uint32_t lastCount = 0, got = 0, gotThisSecond = 0, lostThisSecond = 0;
volatile uint32_t lastRxUs = 0, worstGapUs = 0;
volatile uint16_t ch[8];
volatile int rssi = 0;
uint32_t lastPrintMs = 0, lastStatsMs = 0;

// runs every time any esp-now packet arrives
void onPacket(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) return; // wrong size, not ours (or the beacon's packet layout changed)
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (memcmp(p.tag, "CUDRONE7", 8) != 0) return; // wrong tag, not ours

  uint32_t now = micros();
  if (got > 0) {
    if (p.count > lastCount + 1) lostThisSecond += p.count - lastCount - 1; // gap in the counter = lost on the way
    if (now - lastRxUs > worstGapUs) worstGapUs = now - lastRxUs;
  }
  // (count going backwards = beacon restarted, just carry on from there)
  lastCount = p.count;
  lastRxUs = now;
  got++;
  gotThisSecond++;
  rssi = info->rx_ctrl->rssi;
  for (int i = 0; i < 8; i++) ch[i] = p.ch[i];
}

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false); // radio stays awake. by default it naps to save power and misses packets while asleep
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  esp_now_register_recv_cb(onPacket);

  uint8_t me[6];
  esp_wifi_get_mac(WIFI_IF_STA, me); // this board's radio address
  char mac[18];
  snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", me[0], me[1], me[2], me[3], me[4], me[5]);
  Serial.printf("listening on channel %d, my mac %s\n", CHANNEL, mac);
}

void loop() {
  // 10 times a second, the controls
  if (millis() - lastPrintMs >= 100) {
    lastPrintMs = millis();
    if (got > 0 && micros() - lastRxUs < 100000) // heard something in the last 100 ms
      // shown 0 to 1, same as the transmitter's screen: 0 = all the way one way, 0.5 = middle, 1 = all the way the other.
      // (the radio carries 1000-2000, the standard rc range. (value - 1000) / 1000 turns that into 0-1)
      Serial.printf("thr %.3f   roll %.3f   pitch %.3f   yaw %.3f   %s   button %d\n",
                    (ch[0] - 1000) / 1000.0, (ch[1] - 1000) / 1000.0, (ch[2] - 1000) / 1000.0, (ch[3] - 1000) / 1000.0,
                    ch[4] > 1500 ? "ARMED" : "disarmed", ch[5] > 1500 ? 1 : 0);
  }

  // once a second, link health
  if (millis() - lastStatsMs >= 1000) {
    lastStatsMs = millis();
    if (gotThisSecond == 0) Serial.println("nothing heard");
    else Serial.printf("-- receiving %lu/s  lost %lu  worst gap %lu us  rssi %d dBm\n",
                       gotThisSecond, lostThisSecond, worstGapUs, rssi);
    gotThisSecond = 0;
    lostThisSecond = 0;
    worstGapUs = 0;
  }
}
