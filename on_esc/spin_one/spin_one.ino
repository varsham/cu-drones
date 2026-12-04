// Spinning one motor. the esp tells the esc how fast with dshot300, nothing else involved (no imu yet).
// PROPS OFF.
//
// wiring, just 2 wires:
//   esc M1 signal -> GPIO 4
//   esc GND       -> esp GND   (the esc reads the signal against its own ground, so they have to share one)
// battery into the esc like normal. esp powered from usb. don't connect the esc's VBAT to the esp (6s = ~25 v)
//
// serial monitor, line ending "Newline". type a number 0-15 = that % speed. just hitting enter = stop.
//
// dshot = the esc protocol real flight controllers use. it's digital: each frame is 16 bits.
//   11 bits throttle: 0 = stop, 1-47 = special commands, 48-2047 = 0-100%
//    1 bit  "send telemetry back" (0, we're not listening)
//    4 bits checksum, so the esc throws out a garbled frame instead of acting on it
// every bit is 3.33 us at dshot300 and starts high. a "1" stays high 2.5 us, a "0" only 1.25 us.
// the esc wants a frame over and over. at power up it waits to see a stream of 0s (stop) before it arms
// (that's the beeps). if the frames ever stop, it stops the motor, which is also the safety net.

const int M1 = 4;
float speed = 0; // 0 to 1. starts at 0 so the first frames are "stop", which is what arms the esc
rmt_data_t frame[16]; // one dshot frame: 16 pulses
char line[8]; // what's being typed
int len = 0;

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity

  // rmt = a hardware block in the esp that plays out (high x ticks, low y ticks) pulses on a pin by itself,
  // so we don't have to hand-time 3 us bits. 10 mhz = 1 tick is 0.1 us
  rmtInit(M1, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);

  Serial.println("props off. type 0-15 for % speed, enter to stop");
}

void loop() {
  // read what's typed. on enter, turn it into a speed
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue; // some terminals send \r\n, skip the \r
    if (c != '\n') {
      if (len < 7) line[len++] = c;
      continue;
    }
    line[len] = 0; // end the string
    len = 0;
    speed = constrain(atof(line), 0, 15) / 100; // atof("") = 0, so a blank enter = stop. capped at 15%
    Serial.printf("speed %.0f%%\n", speed * 100);
  }

  // speed -> dshot throttle number. 0 = stop, otherwise 48 (0%) up to 2047 (100%)
  uint16_t value = (speed > 0) ? (uint16_t)(48 + speed * 1999) : 0;
  uint16_t packet = value << 1; // shift over 1 to make room for the telemetry bit (left as 0)
  uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F; // checksum: xor the three 4-bit chunks together
  packet = (packet << 4) | crc; // stick the checksum on the end. now 16 bits

  // 16 bits -> 16 pulses, top bit first. at 0.1 us per tick: a 1 = 25 high + 8 low, a 0 = 12 high + 21 low
  for (int i = 0; i < 16; i++) {
    bool one = packet & (0x8000 >> i);
    frame[i].level0 = 1;
    frame[i].duration0 = one ? 25 : 12; // high part
    frame[i].level1 = 0;
    frame[i].duration1 = one ? 8 : 21;  // low part
  }
  rmtWrite(M1, frame, 16, 10); // send it, wait for it to finish (53 us)

  delay(1); // a frame every ~1 ms. plenty, the esc just needs them to keep coming
}
