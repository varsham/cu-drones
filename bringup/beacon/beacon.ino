// Sending side of the radio link: the controller. reads the sticks and broadcasts them, starts the moment it gets power.
// uses esp-now: the esp's own short-packet radio mode, no router or wifi network needed. same antenna as wifi/bluetooth.
// sends a packet every 1 ms (1000/s, about what fast drone radio links do): a tag nobody else would send ("CUDRONE7"),
// a counter that goes up every packet (so the listener can spot lost ones), and 8 channels of control values.
// listen.ino on the flight controller esp catches them.
//
// the flight controller loop runs at 8 khz but it doesn't need a new command every loop, it just uses the newest one.
// 1000/s means the command it's using is never more than ~1 ms old.
//
// channels: raw analogRead (0-4095) for pots/joystick axes, 0 or 1 for buttons, 0 if unused.
//   ch[0] throttle pot   ch[1] joystick x   ch[2] joystick y   ch[3] joystick button   ch[4]-ch[7] spare
// ANALOG PINS MUST BE GPIO 1-10 (adc1). gpio 11-20 (adc2) don't read while the radio is on.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int CHANNEL = 11;          // wifi channel, both sides the same. 11 was the least crowded in the makerspace
const uint32_t PERIOD_US = 1000; // one packet every 1000 us = 1000 a second
uint8_t everyone[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; // broadcast address: any esp listening gets it

// the controls' pins (gpio numbers, not header positions). -1 = not wired, that channel just sends 0
const int POT_PIN = 4;
const int JOY_X_PIN = 5;
const int JOY_Y_PIN = 6;
const int JOY_BTN_PIN = 7; // button to GND, uses the internal pullup

struct __attribute__((packed)) Packet { // packed = no hidden gaps, so both esps agree byte for byte
  char tag[8];    // "CUDRONE7", so the listener ignores anything that isn't us
  uint32_t count; // goes up by 1 every packet
  uint16_t ch[8]; // the controls, see top
};
Packet p = {{'C', 'U', 'D', 'R', 'O', 'N', 'E', '7'}, 0, {0}};

uint32_t lastSendUs = 0, lastPrintMs = 0;
uint32_t sentThisSecond = 0, failedThisSecond = 0;

void setup() {

  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0); // on the native usb port: never wait. with nobody reading, prints get dropped instead of stalling the sending
#endif
  delay(1000); // set baud rate, delay to add padding for connection sanity

  if (JOY_BTN_PIN >= 0) pinMode(JOY_BTN_PIN, INPUT_PULLUP);
  analogReadResolution(12); // 0-4095
  // 11 db = the pin reads the full 0-3.3 v range (default only goes to ~1 v)
  if (POT_PIN >= 0) analogSetPinAttenuation(POT_PIN, ADC_11db);
  if (JOY_X_PIN >= 0) analogSetPinAttenuation(JOY_X_PIN, ADC_11db);
  if (JOY_Y_PIN >= 0) analogSetPinAttenuation(JOY_Y_PIN, ADC_11db);

  WiFi.mode(WIFI_STA); // radio on, not joining anything
  WiFi.setSleep(false); // radio stays awake. by default it naps to save power and misses packets while asleep
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  // default is the slowest wifi speed (1 mbit, long preamble): each packet hogs the air ~1 ms and we can't keep up 1000/s.
  // 6 mbit = each packet takes ~0.1 ms. still a sturdy speed, slightly less range
  esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M);

  esp_now_peer_info_t peer = {}; // tell esp-now about the "everyone" address so we're allowed to send to it
  memcpy(peer.peer_addr, everyone, 6);
  peer.channel = CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  uint8_t me[6];
  esp_wifi_get_mac(WIFI_IF_STA, me); // this board's radio address
  char mac[18];
  snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", me[0], me[1], me[2], me[3], me[4], me[5]);
  Serial.printf("beacon up. my mac %s, channel %d\n", mac, CHANNEL);
  lastSendUs = micros();
}

void loop() {
  // every 1 ms: read the controls, send one packet
  uint32_t now = micros();
  if (now - lastSendUs >= PERIOD_US) {
    lastSendUs += PERIOD_US;
    if (now - lastSendUs > 10 * PERIOD_US) lastSendUs = now; // fell way behind (shouldn't), don't try to catch up in a burst

    // read the controls, one reading each. each analogRead is ~20 us, plenty of room in 1 ms.
    // (no averaging 16 readings here like the standalone reader did: that's ~3 ms and would kill the 1000/s.
    // sending every reading raw at 1000/s is better anyway, the flight controller smooths them)
    p.ch[0] = (POT_PIN >= 0) ? analogRead(POT_PIN) : 0;
    p.ch[1] = (JOY_X_PIN >= 0) ? analogRead(JOY_X_PIN) : 0;
    p.ch[2] = (JOY_Y_PIN >= 0) ? analogRead(JOY_Y_PIN) : 0;
    p.ch[3] = (JOY_BTN_PIN >= 0) ? !digitalRead(JOY_BTN_PIN) : 0; // pressed = 1
    // ch[4]-ch[7] spare, stay 0

    p.count++;
    if (esp_now_send(everyone, (uint8_t *)&p, sizeof(p)) == ESP_OK) sentThisSecond++; // fire and forget, broadcasts get no ack
    else failedThisSecond++; // radio's queue was full, that packet never left
  }

  // once a second, how it's going
  if (millis() - lastPrintMs >= 1000) {
    lastPrintMs = millis();
    Serial.printf("sending %lu/s  failed %lu  ch %u %u %u %u %u %u %u %u\n", sentThisSecond, failedThisSecond,
                  p.ch[0], p.ch[1], p.ch[2], p.ch[3], p.ch[4], p.ch[5], p.ch[6], p.ch[7]);
    sentThisSecond = 0;
    failedThisSecond = 0;
  }
}
