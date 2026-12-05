// Spinning all 4 motors, one at a time or together, to check the order and which way each one spins.
// same dshot as spin_one, just 4 pins. also lets you flip a motor's direction from here (saved in the esc).
// PROPS OFF.
//
// wiring, 5 wires:
//   esc M1 signal -> GPIO 4    should be rear right,  spinning cw  (seen from above)
//   esc M2 signal -> GPIO 5    should be front right, spinning ccw
//   esc M3 signal -> GPIO 6    should be rear left,   spinning ccw
//   esc M4 signal -> GPIO 7    should be front left,  spinning cw
//   esc GND       -> esp GND
//
//          front
//      M4 cw     M2 ccw
//            esp
//      M3 ccw    M1 cw
//          back
// (betaflight's quad x order. diagonal pairs spin the same way so their twisting cancels out)
//
// serial monitor, line ending "Newline":
//   2 10     spin only M2 at 10%      (check it's the right corner)
//   a 8      spin all 4 at 8%
//   r 2      reverse M2's direction   (only while stopped. saved in the esc, sticks after power off)
//   n 2      put M2 back to normal direction
//   enter    stop everything
// to see the direction, put a bit of tape on the motor bell, or gently touch it with a piece of paper.

const int MOTOR_PINS[4] = {4, 5, 6, 7}; // M1, M2, M3, M4
float speed[4] = {0, 0, 0, 0}; // 0 to 1 each
int cmd[4] = {0, 0, 0, 0};     // dshot command to send instead of a speed (7 = normal dir, 8 = reversed dir)
int cmdLeft[4] = {0, 0, 0, 0}; // how many more command frames to send to each motor
rmt_data_t frame[4][16]; // one dshot frame per motor
char line[16];
int len = 0;

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity

  // one rmt channel per motor. the esp32-s3 has exactly 4 for sending
  for (int k = 0; k < 4; k++) rmtInit(MOTOR_PINS[k], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000); // 0.1 us ticks

  Serial.println("props off. '2 10' = M2 at 10%, 'a 8' = all at 8%, 'r 2' = reverse M2, enter = stop");
}

void loop() {
  // read what's typed
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < 15) line[len++] = c;
      continue;
    }
    line[len] = 0;
    len = 0;
    int k;
    float n;
    bool stopped = (speed[0] == 0 && speed[1] == 0 && speed[2] == 0 && speed[3] == 0);

    if (sscanf(line, "a %f", &n) == 1) {
      for (int j = 0; j < 4; j++) speed[j] = constrain(n, 0, 15) / 100; // all 4, capped at 15%
      Serial.printf("all at %.0f%%\n", speed[0] * 100);
    } else if (sscanf(line, "%d %f", &k, &n) == 2 && k >= 1 && k <= 4) {
      for (int j = 0; j < 4; j++) speed[j] = 0; // only the one you asked for
      speed[k - 1] = constrain(n, 0, 15) / 100;
      Serial.printf("M%d at %.0f%%\n", k, speed[k - 1] * 100);
    } else if ((line[0] == 'r' || line[0] == 'n') && sscanf(line + 1, "%d", &k) == 1 && k >= 1 && k <= 4) {
      if (!stopped) {
        Serial.println("stop first (hit enter), the esc ignores direction changes while spinning");
      } else {
        // dshot command 7 = spin direction normal, 8 = reversed. then command 12 = save it in the esc.
        // the esc only listens to a command if it shows up ~6+ times in a row, so we send each one 10 times
        cmd[k - 1] = (line[0] == 'r') ? 8 : 7;
        cmdLeft[k - 1] = 1020; // ~1 s of stop first (no props = it coasts a while), then 10 direction, then 10 "save"
        Serial.printf("M%d direction set to %s\n", k, line[0] == 'r' ? "reversed" : "normal");
      }
    } else {
      for (int j = 0; j < 4; j++) speed[j] = 0; // anything else, including a blank enter: stop
      Serial.println("stop");
    }
  }

  for (int k = 0; k < 4; k++) {
    uint16_t value;
    uint16_t telemetry;
    if (cmdLeft[k] > 20) {
      // waiting for the motor to actually stop spinning. the esc ignores commands while it's still turning
      value = 0;
      telemetry = 0;
      cmdLeft[k]--;
    } else if (cmdLeft[k] > 0) {
      // sending a command: first 10 frames the direction command, last 10 the save command (12).
      // the esc wants the telemetry bit set to 1 on commands, it's how it knows they're deliberate
      value = (cmdLeft[k] > 10) ? cmd[k] : 12;
      telemetry = 1;
      cmdLeft[k]--;
    } else {
      value = (speed[k] > 0) ? (uint16_t)(48 + speed[k] * 1999) : 0; // same as spin_one
      telemetry = 0;
    }
    uint16_t packet = (value << 1) | telemetry;
    uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    packet = (packet << 4) | crc;

    for (int i = 0; i < 16; i++) {
      bool one = packet & (0x8000 >> i);
      frame[k][i].level0 = 1;
      frame[k][i].duration0 = one ? 25 : 12;
      frame[k][i].level1 = 0;
      frame[k][i].duration1 = one ? 8 : 21;
    }
    rmtWriteAsync(MOTOR_PINS[k], frame[k], 16); // start sending and move on, so all 4 go out at about the same time
  }

  delay(1); // ~1000 frames a second per motor
}
