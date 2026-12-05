// Step 0: does the esc actually understand what the esp sends? checked without spinning anything.
// the esp sends "stop" frames, and every 100 ms flips the telemetry bit on one motor's frame. that bit means
// "send me your stats". the esc answers on its TLM wire with 10 bytes (voltage, temp, ...) and a checksum.
// a good answer can only happen if the esc decoded our frame: right pin, shared ground, right timing, right crc.
// so it's proof the esc got it, with the motor never turning. PROPS OFF anyway.
//
// wiring (esc 8 pin harness -> esp32-s3). check the labels on your board, usual order is VBAT TLM GND CURR M1-M4
//   M1 -> GPIO 4    M2 -> GPIO 5    M3 -> GPIO 6    M4 -> GPIO 7    (any you leave off just show "no reply")
//   GND -> esp GND  the esc reads the signal against its own ground, so they have to share one
//   TLM -> GPIO 18  the esc talks back on this. all 4 escs share this one wire, so we ask one motor at a time
//   VBAT, CURR: leave off. VBAT is raw battery (6s ~25 v), it would kill the esp
// battery into the esc, esp on usb.
//
// what the esc wants in (dshot300): a 16 bit frame, over and over, forever
//   11 bits throttle: 0 = stop, 1-47 = commands, 48-2047 = 0-100%
//    1 bit  telemetry request: 1 = "answer me on the TLM wire"
//    4 bits crc = (v ^ v>>4 ^ v>>8) & 0xF over the first 12 bits. a frame with a wrong crc gets thrown away
//   each bit is 3.33 us and starts high. "1" = high 2.5 us, "0" = high 1.25 us
//   at power up it waits for a stream of 0s (stop) before it arms. that's the beeps
//
// what comes back (kiss telemetry, what betaflight reads): 115200 baud, 10 bytes, within ~1 ms
//   [0] temp C   [1,2] voltage 0.01 V   [3,4] current 0.01 A   [5,6] used mAh   [7,8] erpm/100   [9] crc8
//
// the test also sends a deliberately broken frame now and then (bad crc + telemetry bit). the esc should
// ignore it and NOT answer. that shows it's really checking our frames, not just answering anything.
//
// pass (see the printout):
//   - beeps at power up (armed on our stop frames)
//   - every motor you wired: ok close to 100%, timeouts and bad crc ~0
//   - the voltage matches a multimeter on the battery (or the battery checker) within a few tenths
//   - "answered broken" stays 0
//   - erpm 0, nothing spins

#include "driver/gpio.h"
const int MOTOR_PINS[4] = {4, 5, 6, 7}; // M1, M2, M3, M4
const int TLM = 18;                     // esc telemetry in
rmt_data_t frame[4][16];                // one dshot frame per motor

// per motor results, printed every 2 s
int good[4], timeouts[4], badCrc[4], brokenIgnored[4], brokenAnswered[4];
float volts[4], amps[4];
int temp[4], mah[4], erpm[4];

int requestNum = 0;      // counts requests, picks the motor
bool waiting = false;    // asked someone, waiting for their 10 bytes
int who = 0;             // which motor we asked
bool broken = false;     // was that request the deliberately broken frame
uint32_t askedAt = 0;    // millis when we asked
uint32_t lastPrint = 0;

// crc8 the way the esc does it (poly 0x07), over the first 9 bytes
uint8_t crc8(uint8_t *b, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    crc ^= b[i];
    for (int j = 0; j < 8; j++) crc = (crc & 0x80) ? (crc << 1) ^ 0x07 : (crc << 1);
  }
  return crc;
}

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity

  // esc talks back at 115200 on TLM. rx only, we never send on it
  Serial1.begin(115200, SERIAL_8N1, TLM, -1);
  gpio_pullup_en((gpio_num_t)TLM); // 4 escs share the wire and let go of it when quiet, pullup keeps it idle high

  // one rmt channel per motor, 10 mhz = 0.1 us ticks
  for (int k = 0; k < 4; k++) rmtInit(MOTOR_PINS[k], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);

  Serial.println("sending stop frames. listen for the esc beeps. asking for telemetry from 5 s");
}

void loop() {
  uint32_t now = millis();

  // time for a new request? (after 5 s of stop frames so the esc is surely armed, like betaflight waits)
  bool requestNow = false;
  if (now > 5000 && !waiting && now - askedAt >= 100) {
    who = requestNum % 4;                     // M1, M2, M3, M4, M1, ...
    broken = (requestNum / 4) % 10 == 9;      // every 10th round is the broken-frame check
    requestNum++;
    while (Serial1.available()) Serial1.read(); // throw away anything stale
    requestNow = true;
    waiting = true;
    askedAt = now;
  }

  // build + send a stop frame for each motor. the asked motor gets the telemetry bit
  for (int k = 0; k < 4; k++) {
    uint16_t telemetry = (requestNow && k == who) ? 1 : 0;
    uint16_t packet = (0 << 1) | telemetry; // throttle 0 = stop
    uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    if (requestNow && k == who && broken) crc ^= 0x01; // flip one crc bit on purpose
    packet = (packet << 4) | crc;
    for (int i = 0; i < 16; i++) {
      bool one = packet & (0x8000 >> i);
      frame[k][i].level0 = 1;
      frame[k][i].duration0 = one ? 25 : 12; // high part
      frame[k][i].level1 = 0;
      frame[k][i].duration1 = one ? 8 : 21;  // low part
    }
    rmtWriteAsync(MOTOR_PINS[k], frame[k], 16);
  }
  delay(1); // ~1000 frames a second per motor

  // waiting on an answer: 10 bytes takes ~0.9 ms at 115200, give it 20 ms
  if (waiting) {
    if (Serial1.available() >= 10) {
      uint8_t b[10];
      Serial1.readBytes(b, 10);
      if (broken) {
        brokenAnswered[who]++; // it should have thrown that frame away
      } else if (crc8(b, 9) != b[9]) {
        badCrc[who]++; // something came back but garbled (wiring/noise, or two escs talking at once)
      } else {
        good[who]++;
        temp[who] = b[0];
        volts[who] = ((b[1] << 8) | b[2]) / 100.0;
        amps[who] = ((b[3] << 8) | b[4]) / 100.0;
        mah[who] = (b[5] << 8) | b[6];
        erpm[who] = ((b[7] << 8) | b[8]) * 100;
      }
      waiting = false;
    } else if (now - askedAt > 20) {
      if (broken) brokenIgnored[who]++; // silence is the right answer to a broken frame
      else timeouts[who]++;            // no answer: not wired, not armed, or not decoding us
      waiting = false;
    }
  }

  // results every 2 s
  if (now - lastPrint >= 2000 && now > 5000) {
    lastPrint = now;
    for (int k = 0; k < 4; k++) {
      Serial.printf("M%d  ok:%4d  timeout:%4d  bad crc:%3d  |  %5.2f V  %3d C  %5.2f A  %4d mAh  %6d erpm  |  broken frame ignored:%3d answered:%d\n",
                    k + 1, good[k], timeouts[k], badCrc[k], volts[k], temp[k], amps[k], mah[k], erpm[k],
                    brokenIgnored[k], brokenAnswered[k]);
    }
    Serial.println();
  }
}
