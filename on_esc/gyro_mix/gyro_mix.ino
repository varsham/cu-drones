// Gyro straight into the motors. cube.ino's 8 khz gyro read + spin_all's dshot, joined by a mixer. no pid yet.
// every motor runs at the throttle you type, plus a nudge that pushes against whatever rotation the gyro sees.
// PROPS OFF. set some throttle, then rock the frame by hand: the side that's dipping should speed up,
// the side that's rising should slow down. hold it still and all 4 go back to the same speed.
// (it only reacts to turning, not to being tilted. hold it tilted and still = all equal again. angles come later)
//
// wiring: same as spin_all, plus the imu like cube.ino
//   esc M1 -> GPIO 4 (rear right, cw)    esc M2 -> GPIO 5 (front right, ccw)
//   esc M3 -> GPIO 6 (rear left, ccw)    esc M4 -> GPIO 7 (front left, cw)
//   esc GND -> esp GND.   imu on sck 12, miso 13, mosi 11, cs 10
//
// axes: imu x forward, y left, z up. roll + = left side up, pitch + = nose down, yaw + = nose left
// if the cube test said otherwise, flip it in the "axis fix" line
//
// serial monitor, line ending "Newline":
//   t 8      all motors at 8% (capped at 15%)
//   enter    stop (anything that isn't "t N" stops too)

#include <SPI.h>
const int CS = 10;
const int MOTOR_PINS[4] = {4, 5, 6, 7}; // M1, M2, M3, M4
const float LSB_PER_DPS = 16.4; // +-2000 deg/s: 16.4 raw counts = 1 deg/s
const float DT = 1.0 / 8000; // seconds between reads (125 us)
const int MIX_EVERY = 2;     // mix + send motors every 2nd read = 4 khz

// gyro lowpass (pt1), same as one_shot. cuts the motor buzz out of the gyro before it goes back into the motors
const float GYRO_CUTOFF_HZ = 150;
const float GYRO_K = DT / (DT + 1.0 / (2 * PI * GYRO_CUTOFF_HZ));

// how hard to push back: fraction of motor per deg/s of rotation. rocking by hand is ~100 deg/s -> 0.05 = 5% motor.
// this is just a P term with the target always 0 ("don't rotate"). step 4 adds the target, I and D
const float GAIN = 0.0005;
const float NUDGE_LIMIT = 0.08; // one axis can push at most 8% motor
const float MOTOR_MIN = 0.02;   // while throttled up never drop below this, or the esc would see "stop"
const float MOTOR_CAP = 0.20;   // throttle cap 15% + room for the nudge

volatile float throttleIn = 0; // 0 to 1, the laptop writes it, mixTask reads it
float biasX = 0, biasY = 0, biasZ = 0; // gyro sitting still, measured in setup
QueueHandle_t q; // mailbox: latest gyro + motors for printTask
TaskHandle_t mixHandle;
hw_timer_t *timer;
volatile uint32_t readsThisSecond = 0, missedThisSecond = 0, slowestReadUs = 0;

// every 125 us, wake mixTask. same as cube.ino
void IRAM_ATTR onTimer() {
  BaseType_t wokeSomething = pdFALSE;
  vTaskNotifyGiveFromISR(mixHandle, &wokeSomething);
  portYIELD_FROM_ISR(wokeSomething);
}

void mixTask(void *param) {
  uint8_t b[6]; // gyro x, y, z, 2 bytes each
  float fgx = 0, fgy = 0, fgz = 0; // lowpassed gyro, deg/s
  float motor[4] = {0, 0, 0, 0};   // 0 to 1, 0 = stopped
  rmt_data_t frame[4][16];         // one dshot frame per motor
  int tick = 0, printCount = 0;

  while (true) {
    uint32_t pokes = ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // sleep till the timer pokes
    if (pokes > 1) missedThisSecond += pokes - 1;
    int64_t start = esp_timer_get_time();

    // read the 6 gyro bytes, exactly like cube.ino
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x25 | 0x80); // read starting at GYRO_DATA_X1
    for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();

    float gx = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS - biasX;
    float gy = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_DPS - biasY;
    float gz = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_DPS - biasZ;
    // axis fix: e.g. gx = -gx; if roll came out backwards in the cube test

    // lowpass: move a fraction GYRO_K toward the new reading
    fgx += GYRO_K * (gx - fgx);
    fgy += GYRO_K * (gy - fgy);
    fgz += GYRO_K * (gz - fgz);

    tick++;
    if (tick == MIX_EVERY) {
      tick = 0;

      // push against the rotation: rolling + (left side coming up) -> roll nudge is negative, etc
      float r = constrain(-GAIN * fgx, -NUDGE_LIMIT, NUDGE_LIMIT);
      float p = constrain(-GAIN * fgy, -NUDGE_LIMIT, NUDGE_LIMIT);
      float y = constrain(-GAIN * fgz, -NUDGE_LIMIT, NUDGE_LIMIT);

      // mixer, same as one_shot:
      //   roll + -> left motors (M3, M4) up.  pitch + -> rear motors (M1, M3) up.  yaw + -> cw motors (M1, M4) up
      float base = throttleIn;
      if (base > 0) {
        motor[0] = base - r + p + y; // M1 rear right, cw
        motor[1] = base - r - p - y; // M2 front right, ccw
        motor[2] = base + r + p - y; // M3 rear left, ccw
        motor[3] = base + r - p + y; // M4 front left, cw
        for (int k = 0; k < 4; k++) motor[k] = constrain(motor[k], MOTOR_MIN, MOTOR_CAP);
      } else {
        for (int k = 0; k < 4; k++) motor[k] = 0; // no throttle = stopped, no nudging
      }

      // dshot300 out, same frame building as spin_all (48-2047 = 0-100%, 0 = stop, checksum on the end)
      for (int k = 0; k < 4; k++) {
        uint16_t value = (motor[k] > 0) ? (uint16_t)(48 + motor[k] * 1999) : 0;
        uint16_t packet = value << 1; // telemetry bit 0
        uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
        packet = (packet << 4) | crc;
        for (int i = 0; i < 16; i++) {
          bool one = packet & (0x8000 >> i);
          frame[k][i].level0 = 1;
          frame[k][i].duration0 = one ? 25 : 12; // 0.1 us ticks
          frame[k][i].level1 = 0;
          frame[k][i].duration1 = one ? 8 : 21;
        }
        rmtWriteAsync(MOTOR_PINS[k], frame[k], 16);
      }

      // 10 times a second hand the latest numbers to printTask
      printCount++;
      if (printCount == 400) {
        float status[7] = {fgx, fgy, fgz, motor[0], motor[1], motor[2], motor[3]};
        xQueueOverwrite(q, status);
        printCount = 0;
      }
    }

    readsThisSecond++;
    uint32_t took = esp_timer_get_time() - start;
    if (took > slowestReadUs) slowestReadUs = took;
  }
}

// core 0: typing in, printing out
void printTask(void *param) {
  float s[7];
  char line[16];
  int len = 0;
  int64_t lastStats = esp_timer_get_time();

  while (true) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r') continue;
      if (c != '\n') {
        if (len < 15) line[len++] = c;
        continue;
      }
      line[len] = 0;
      len = 0;
      float n;
      if (sscanf(line, "t %f", &n) == 1) throttleIn = constrain(n, 0, 15) / 100; // capped at 15%
      else throttleIn = 0; // blank enter or anything else = stop
      Serial.printf("throttle %.0f%%\n", throttleIn * 100);
    }

    if (xQueueReceive(q, s, pdMS_TO_TICKS(10))) {
      Serial.printf("gyro r:%7.1f p:%7.1f y:%7.1f deg/s  |  M1:%5.1f M2:%5.1f M3:%5.1f M4:%5.1f %%\n",
                    s[0], s[1], s[2], s[3] * 100, s[4] * 100, s[5] * 100, s[6] * 100);
    }

    if (esp_timer_get_time() - lastStats >= 1000000) {
      Serial.printf("rate: %lu reads/s, missed: %lu, slowest: %lu us\n", readsThisSecond, missedThisSecond, slowestReadUs);
      readsThisSecond = 0;
      missedThisSecond = 0;
      slowestReadUs = 0;
      lastStats = esp_timer_get_time();
    }
  }
}

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity
  SPI.begin(12, 13, 11, CS); // (sck, miso, mosi, cs)
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH);

  // gyro to 8 khz, +-2000 deg/s
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x4F); // GYRO_CONFIG0
  SPI.transfer(0x03);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();

  // gyro on, low noise. accel stays off, nothing here uses it
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x4E); // PWR_MGMT0
  SPI.transfer(0x0C);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  delay(100); // spin up

  // bias: 500 reads sitting still, average = what "not moving" reads as
  Serial.println("calibrating, keep it still...");
  float sumX = 0, sumY = 0, sumZ = 0;
  uint8_t b[6];
  for (int i = 0; i < 500; i++) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x25 | 0x80);
    for (int j = 0; j < 6; j++) b[j] = SPI.transfer(0x00);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();
    sumX += (int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS;
    sumY += (int16_t)((b[2] << 8) | b[3]) / LSB_PER_DPS;
    sumZ += (int16_t)((b[4] << 8) | b[5]) / LSB_PER_DPS;
    delay(2);
  }
  biasX = sumX / 500;
  biasY = sumY / 500;
  biasZ = sumZ / 500;
  Serial.printf("bias: %.3f %.3f %.3f deg/s\n", biasX, biasY, biasZ);

  // 4 rmt channels, one per motor, 0.1 us ticks
  for (int k = 0; k < 4; k++) rmtInit(MOTOR_PINS[k], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);

  q = xQueueCreate(1, sizeof(float) * 7);
  xTaskCreatePinnedToCore(printTask, "print", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(mixTask, "mix", 8192, NULL, 4, &mixHandle, 1);

  // 8 khz beat. from here the esc gets "stop" frames 4000x a second, which arms it (beeps)
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 125, true, 0);

  Serial.println("props off. t 8 = all motors 8%, then rock it. enter = stop");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // nothing here
}
