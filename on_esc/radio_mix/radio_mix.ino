// gyro_mix, but driven by the radio instead of typing. the transmitter (bringup/beacon) is the throttle and sticks.
// every motor runs at the throttle from the pot, plus a nudge toward whatever rotation the sticks ask for:
// joystick centered = "don't rotate" (exactly gyro_mix), joystick pushed = "rotate this way at up to 200 deg/s".
// still only a P term (no I, D, no angles yet). step 4 adds those.
// PROPS OFF. throttle capped at 15% like gyro_mix.
//
// arming, all of these or the motors stay stopped:
//   - the transmitter's arm switch (ch4) goes from off to on WHILE the throttle is down. switching on with the pot up does nothing
//   - packets keep coming. none for 100 ms (out of range, transmitter off, battery died) = failsafe: motors stop and it
//     stays disarmed until you switch arm off and on again with throttle down. so it can't take off by itself when the link comes back
//   - typing anything + enter in the serial monitor = disarm too (the laptop kill switch)
//
// wiring: same as gyro_mix
//   esc M1 -> GPIO 4 (rear right, cw)    esc M2 -> GPIO 5 (front right, ccw)
//   esc M3 -> GPIO 6 (rear left, ccw)    esc M4 -> GPIO 7 (front left, cw)
//   esc GND -> esp GND.   imu on sck 12, miso 13, mosi 11, cs 10
//
// axes: imu x forward, y left, z up. roll + = left side up, pitch + = nose down, yaw + = nose left
// sticks (standard rc, 1000-2000, 1500 center, from the transmitter): roll stick right = roll right = left side up = roll +.
// pitch stick forward = nose down = pitch +. so both map straight across. yaw stick isn't wired yet (sends 1500)

#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int CS = 10;
const int MOTOR_PINS[4] = {4, 5, 6, 7}; // M1, M2, M3, M4
const float LSB_PER_DPS = 16.4; // +-2000 deg/s: 16.4 raw counts = 1 deg/s
const float DT = 1.0 / 8000; // seconds between reads (125 us)
const int MIX_EVERY = 2;     // mix + send motors every 2nd read = 4 khz

const float GYRO_CUTOFF_HZ = 150; // gyro lowpass, same as gyro_mix
const float GYRO_K = DT / (DT + 1.0 / (2 * PI * GYRO_CUTOFF_HZ));

const float GAIN = 0.0005;      // fraction of motor per deg/s of error, same as gyro_mix
const float NUDGE_LIMIT = 0.08; // one axis can push at most 8% motor
const float MOTOR_MIN = 0.02;   // while armed + throttled up never drop below this, or the esc would see "stop"
const float MOTOR_CAP = 0.20;   // throttle cap 15% + room for the nudge
const float THROTTLE_CAP = 0.15; // pot all the way up = 15%
const float MAX_RATE = 200;     // full stick = rotate at 200 deg/s
const uint32_t FAILSAFE_US = 100000; // 100 ms without a packet = stop

// radio, same packet and channel as bringup/beacon + bringup/listen
const int CHANNEL = 11;
struct __attribute__((packed)) Packet {
  char tag[8];
  uint32_t count;
  uint16_t ch[8]; // 0 thr, 1 roll, 2 pitch, 3 yaw, 4 arm, 5 button
};
volatile uint16_t rc[8] = {1000, 1500, 1500, 1500, 1000, 1000, 1500, 1500}; // newest sticks
volatile uint32_t lastRxUs = 0;     // when the newest packet arrived
volatile bool gotAny = false;
volatile uint32_t packetsThisSecond = 0, lostThisSecond = 0;
volatile uint32_t lastCount = 0;
volatile bool killFromLaptop = false;

float biasX = 0, biasY = 0, biasZ = 0;
QueueHandle_t q; // mailbox: latest numbers for printTask
TaskHandle_t mixHandle;
hw_timer_t *timer;
volatile uint32_t readsThisSecond = 0, missedThisSecond = 0, slowestReadUs = 0;

// the radio calls this (on core 0) for every esp-now packet
void onPacket(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  if (memcmp(p.tag, "CUDRONE7", 8) != 0) return;
  if (gotAny && p.count > lastCount + 1) lostThisSecond += p.count - lastCount - 1;
  lastCount = p.count;
  for (int i = 0; i < 8; i++) rc[i] = p.ch[i];
  lastRxUs = micros();
  gotAny = true;
  packetsThisSecond++;
}

// every 125 us, wake mixTask. same as cube.ino
void IRAM_ATTR onTimer() {
  BaseType_t wokeSomething = pdFALSE;
  vTaskNotifyGiveFromISR(mixHandle, &wokeSomething);
  portYIELD_FROM_ISR(wokeSomething);
}

void mixTask(void *param) {
  uint8_t b[6];
  float fgx = 0, fgy = 0, fgz = 0; // lowpassed gyro, deg/s
  float motor[4] = {0, 0, 0, 0};   // 0 to 1, 0 = stopped
  rmt_data_t frame[4][16];
  int tick = 0, printCount = 0;
  bool armed = false;
  bool armSwitchWas = true; // start as "was on", so a transmitter already switched on at boot doesn't count as a fresh flip

  while (true) {
    uint32_t pokes = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (pokes > 1) missedThisSecond += pokes - 1;
    int64_t start = esp_timer_get_time();

    // read the 6 gyro bytes, exactly like cube.ino
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x25 | 0x80);
    for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();

    float gx = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS - biasX;
    float gy = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_DPS - biasY;
    float gz = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_DPS - biasZ;
    // axis fix: e.g. gx = -gx; if roll came out backwards in the cube test

    fgx += GYRO_K * (gx - fgx);
    fgy += GYRO_K * (gy - fgy);
    fgz += GYRO_K * (gz - fgz);

    tick++;
    if (tick == MIX_EVERY) {
      tick = 0;

      // copy the newest sticks once, so they can't change halfway through the math
      uint16_t thr = rc[0], rollStick = rc[1], pitchStick = rc[2], yawStick = rc[3], armStick = rc[4];
      bool linkOk = gotAny && (micros() - lastRxUs < FAILSAFE_US);
      bool armSwitch = armStick > 1800;

      // arming rules (see top)
      if (!linkOk || !armSwitch || killFromLaptop) {
        armed = false;
        killFromLaptop = false;
      } else if (armSwitch && !armSwitchWas && thr < 1050) {
        armed = true; // fresh flip to on, throttle down
      }
      if (linkOk) armSwitchWas = armSwitch; // while the link is down, remember it as it was. coming back still switched on is not a fresh flip

      // sticks -> how fast we want to be rotating, deg/s
      float wantRoll = (rollStick - 1500) / 500.0 * MAX_RATE;
      float wantPitch = (pitchStick - 1500) / 500.0 * MAX_RATE;
      float wantYaw = (yawStick - 1500) / 500.0 * MAX_RATE;

      // push toward the wanted rotation: the gap between wanted and measured, times GAIN
      float r = constrain(GAIN * (wantRoll - fgx), -NUDGE_LIMIT, NUDGE_LIMIT);
      float p = constrain(GAIN * (wantPitch - fgy), -NUDGE_LIMIT, NUDGE_LIMIT);
      float y = constrain(GAIN * (wantYaw - fgz), -NUDGE_LIMIT, NUDGE_LIMIT);

      // throttle: pot 1000-2000 -> 0 to 15%. bottom 5% of the pot = stopped
      float base = (thr < 1050) ? 0 : constrain((thr - 1000) / 1000.0, 0, 1) * THROTTLE_CAP;

      // mixer, same as gyro_mix
      if (armed && base > 0) {
        motor[0] = base - r + p + y; // M1 rear right, cw
        motor[1] = base - r - p - y; // M2 front right, ccw
        motor[2] = base + r + p - y; // M3 rear left, ccw
        motor[3] = base + r - p + y; // M4 front left, cw
        for (int k = 0; k < 4; k++) motor[k] = constrain(motor[k], MOTOR_MIN, MOTOR_CAP);
      } else {
        for (int k = 0; k < 4; k++) motor[k] = 0;
      }

      // dshot300 out, same as gyro_mix
      for (int k = 0; k < 4; k++) {
        uint16_t value = (motor[k] > 0) ? (uint16_t)(48 + motor[k] * 1999) : 0;
        uint16_t packet = value << 1;
        uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
        packet = (packet << 4) | crc;
        for (int i = 0; i < 16; i++) {
          bool one = packet & (0x8000 >> i);
          frame[k][i].level0 = 1;
          frame[k][i].duration0 = one ? 25 : 12;
          frame[k][i].level1 = 0;
          frame[k][i].duration1 = one ? 8 : 21;
        }
        rmtWriteAsync(MOTOR_PINS[k], frame[k], 16);
      }

      // 10 times a second hand the latest numbers to printTask
      printCount++;
      if (printCount == 400) {
        float status[12] = {fgx, fgy, fgz, motor[0], motor[1], motor[2], motor[3],
                            (float)thr, (float)rollStick, (float)pitchStick, (float)armed, (float)linkOk};
        xQueueOverwrite(q, status);
        printCount = 0;
      }
    }

    readsThisSecond++;
    uint32_t took = esp_timer_get_time() - start;
    if (took > slowestReadUs) slowestReadUs = took;
  }
}

// core 0: kill switch in, printing out
void printTask(void *param) {
  float s[12];
  int64_t lastStats = esp_timer_get_time();

  while (true) {
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\n') {
        killFromLaptop = true;
        Serial.println("DISARMED from laptop. flip arm off and on (throttle down) to re-arm");
      }
    }

    if (xQueueReceive(q, s, pdMS_TO_TICKS(10))) {
      Serial.printf("%s %s | thr %.2f roll %.2f pitch %.2f | gyro r:%6.1f p:%6.1f y:%6.1f | M1:%4.1f M2:%4.1f M3:%4.1f M4:%4.1f %%\n",
                    s[11] ? "link" : "NO LINK", s[10] ? "ARMED   " : "disarmed", (s[7] - 1000) / 1000, (s[8] - 1000) / 1000, (s[9] - 1000) / 1000, // sticks 0-1
                    s[0], s[1], s[2], s[3] * 100, s[4] * 100, s[5] * 100, s[6] * 100);
    }

    if (esp_timer_get_time() - lastStats >= 1000000) {
      Serial.printf("-- loop %lu reads/s, missed %lu, slowest %lu us | radio %lu packets/s, lost %lu\n",
                    readsThisSecond, missedThisSecond, slowestReadUs, packetsThisSecond, lostThisSecond);
      readsThisSecond = 0;
      missedThisSecond = 0;
      slowestReadUs = 0;
      packetsThisSecond = 0;
      lostThisSecond = 0;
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

  // gyro on, low noise
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x4E); // PWR_MGMT0
  SPI.transfer(0x0C);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  delay(100);

  // bias: 500 reads sitting still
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

  // radio: listen for the transmitter. same settings as bringup/listen
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  esp_now_register_recv_cb(onPacket);

  for (int k = 0; k < 4; k++) rmtInit(MOTOR_PINS[k], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);

  q = xQueueCreate(1, sizeof(float) * 12);
  xTaskCreatePinnedToCore(printTask, "print", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(mixTask, "mix", 8192, NULL, 4, &mixHandle, 1);

  // 8 khz beat. the esc gets "stop" frames from here (arms the esc, beeps). motors still need the transmitter armed
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 125, true, 0);

  Serial.println("props off. on the transmitter: throttle down, click to arm, then pot up. enter here = disarm");
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // nothing here
}
