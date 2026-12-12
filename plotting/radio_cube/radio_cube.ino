// Bring-up for the flight controller esp with the imu AND the radio, but NO esc. nothing comes out of the motor pins.
// cube.ino's 8 khz gyro angles + listen.ino's radio + the arming/failsafe/mixer math radio_mix will use, sent to the laptop.
// radio_cube_viewer.py draws the cube and, next to it, the sticks, armed or not, and what each motor WOULD be told.
// so the whole chain (transmitter -> radio -> flight controller -> mixer) gets checked before any motor is plugged in.
//
// order: bringup/listen first (is the link up), then this, then later on_esc/radio_mix (same math, real motors).
//
// wiring: just the imu like cube.ino (sck 12, miso 13, mosi 11, cs 10). transmitter (bringup/beacon) powered nearby.
// run: python3 plotting/radio_cube/radio_cube_viewer.py <port>
//
// what you should see in the viewer:
//   - sticks move -> the stick panel moves (link ok, ~1000 packets/s)
//   - click to arm with the pot down -> ARMED. pot up -> all 4 motor bars rise together (up to 15%)
//   - joystick right -> left motors (M3, M4) up, right ones down. that's what rolls it right. forward -> back motors up
//   - armed, hold the board and rock it -> the dipping side's bars go up (same as gyro_mix)
//   - switch the transmitter off -> NO LINK within 0.1 s, disarmed, bars to 0. switch back on -> stays disarmed till you re-arm

#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const int CS = 10;
const float LSB_PER_DPS = 16.4; // +-2000 deg/s: 16.4 raw counts = 1 deg/s
const float DT = 1.0 / 8000;    // seconds between reads (125 us)
const int MIX_EVERY = 2;        // mixer every 2nd read = 4 khz, like radio_mix

// everything below is the same as radio_mix, so what you see here is what the motors will get
const float GYRO_CUTOFF_HZ = 150;
const float GYRO_K = DT / (DT + 1.0 / (2 * PI * GYRO_CUTOFF_HZ));
const float GAIN = 0.0005;
const float NUDGE_LIMIT = 0.08;
const float MOTOR_MIN = 0.02;
const float MOTOR_CAP = 0.20;
const float THROTTLE_CAP = 0.15;
const float MAX_RATE = 200;
const uint32_t FAILSAFE_US = 100000;

// radio, same packet and channel as bringup/beacon
const int CHANNEL = 11;
struct __attribute__((packed)) Packet {
  char tag[8];
  uint32_t count;
  uint16_t ch[8]; // 0 thr, 1 roll, 2 pitch, 3 yaw, 4 arm, 5 button (1000-2000)
};
volatile uint16_t rc[8] = {1000, 1500, 1500, 1500, 1000, 1000, 1500, 1500};
volatile uint32_t lastRxUs = 0, lastCount = 0;
volatile bool gotAny = false;
volatile uint32_t packetsThisSecond = 0, lostThisSecond = 0;

float biasX = 0, biasY = 0, biasZ = 0;
QueueHandle_t q;
TaskHandle_t gyroHandle;
hw_timer_t *timer;
volatile uint32_t readsThisSecond = 0, missedThisSecond = 0, slowestReadUs = 0;

// the radio calls this (core 0) for every esp-now packet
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

void IRAM_ATTR onTimer() {
  BaseType_t wokeSomething = pdFALSE;
  vTaskNotifyGiveFromISR(gyroHandle, &wokeSomething);
  portYIELD_FROM_ISR(wokeSomething);
}

void gyroTask(void *param) {
  uint8_t b[6];
  float roll = 0, pitch = 0, yaw = 0; // angles for the cube, like cube.ino
  float fgx = 0, fgy = 0, fgz = 0;    // lowpassed rates for the mixer, like gyro_mix
  float motor[4] = {0, 0, 0, 0};
  float wantRoll = 0, wantPitch = 0;
  bool armed = false, linkOk = false;
  bool armSwitchWas = true; // a transmitter already switched on at boot doesn't count as a fresh flip
  int tick = 0, count = 0;

  while (true) {
    uint32_t pokes = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (pokes > 1) missedThisSecond += pokes - 1;
    int64_t start = esp_timer_get_time();

    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x25 | 0x80);
    for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();

    float gx = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS - biasX;
    float gy = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_DPS - biasY;
    float gz = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_DPS - biasZ;

    roll += gx * DT; // cube angles
    pitch += gy * DT;
    yaw += gz * DT;
    fgx += GYRO_K * (gx - fgx); // mixer rates
    fgy += GYRO_K * (gy - fgy);
    fgz += GYRO_K * (gz - fgz);

    tick++;
    if (tick == MIX_EVERY) { // the radio_mix math, minus the dshot
      tick = 0;
      uint16_t thr = rc[0], rollStick = rc[1], pitchStick = rc[2], yawStick = rc[3], armStick = rc[4];
      linkOk = gotAny && (micros() - lastRxUs < FAILSAFE_US);
      bool armSwitch = armStick > 1800;
      if (!linkOk || !armSwitch) armed = false;
      else if (!armSwitchWas && thr < 1050) armed = true;
      if (linkOk) armSwitchWas = armSwitch;

      wantRoll = (rollStick - 1500) / 500.0 * MAX_RATE;
      wantPitch = (pitchStick - 1500) / 500.0 * MAX_RATE;
      float wantYaw = (yawStick - 1500) / 500.0 * MAX_RATE;
      float r = constrain(GAIN * (wantRoll - fgx), -NUDGE_LIMIT, NUDGE_LIMIT);
      float p = constrain(GAIN * (wantPitch - fgy), -NUDGE_LIMIT, NUDGE_LIMIT);
      float y = constrain(GAIN * (wantYaw - fgz), -NUDGE_LIMIT, NUDGE_LIMIT);
      float base = (thr < 1050) ? 0 : constrain((thr - 1000) / 1000.0, 0, 1) * THROTTLE_CAP;

      if (armed && base > 0) {
        motor[0] = base - r + p + y; // M1 rear right, cw
        motor[1] = base - r - p - y; // M2 front right, ccw
        motor[2] = base + r + p - y; // M3 rear left, ccw
        motor[3] = base + r - p + y; // M4 front left, cw
        for (int k = 0; k < 4; k++) motor[k] = constrain(motor[k], MOTOR_MIN, MOTOR_CAP);
      } else {
        for (int k = 0; k < 4; k++) motor[k] = 0;
      }
    }

    count++;
    if (count == 160) { // 50 times a second to the laptop
      count = 0;
      float s[15] = {roll, pitch, yaw, (float)rc[0], (float)rc[1], (float)rc[2], (float)rc[3],
                     (float)armed, (float)linkOk, motor[0], motor[1], motor[2], motor[3], wantRoll, wantPitch};
      xQueueOverwrite(q, s);
    }

    readsThisSecond++;
    uint32_t took = esp_timer_get_time() - start;
    if (took > slowestReadUs) slowestReadUs = took;
  }
}

void printTask(void *param) {
  float s[15];
  int64_t lastStats = esp_timer_get_time();
  uint32_t pps = 0, lost = 0;

  while (true) {
    xQueueReceive(q, s, portMAX_DELAY);
    // one line, comma separated, starts with D so the viewer knows it's data:
    // D,roll,pitch,yaw,thr,rollStick,pitchStick,yawStick,armed,link,m1,m2,m3,m4,wantRoll,wantPitch,packets/s,lost/s
    Serial.printf("D,%.2f,%.2f,%.2f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.4f,%.4f,%.4f,%.4f,%.0f,%.0f,%lu,%lu\n",
                  s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], s[8], s[9], s[10], s[11], s[12], s[13], s[14], pps, lost);

    if (esp_timer_get_time() - lastStats >= 1000000) {
      pps = packetsThisSecond;
      lost = lostThisSecond;
      Serial.printf("rate: %lu reads/s, missed: %lu, slowest: %lu us | radio %lu/s, lost %lu\n",
                    readsThisSecond, missedThisSecond, slowestReadUs, pps, lost);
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
  Serial.println("calibrating, keep the board still...");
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

  // radio, same as bringup/listen
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  esp_now_register_recv_cb(onPacket);

  q = xQueueCreate(1, sizeof(float) * 15);
  xTaskCreatePinnedToCore(printTask, "print", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(gyroTask, "gyro", 8192, NULL, 4, &gyroHandle, 1);

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 125, true, 0);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // nothing here
}
