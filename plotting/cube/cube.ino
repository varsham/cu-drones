// Turning gyro readings into angles at 8000 reads/s and sending them to the laptop, so cube_viewer.py can spin a cube.
//
// 8 khz = the rate real flight controllers read the gyro at, so it's the rate ours will run at too.
// freertos can only wake a task once per ms (1 khz), so a hardware timer fires every 125 us and pokes gyroTask awake.
// the imu defaults to 1 khz output, so setup bumps it to 8 khz.
// gyro-only angles slowly drift. expected, the accelerometer fixes that later.

#include <SPI.h>
const int CS = 10;
const float LSB_PER_DPS = 16.4; // at the default +-2000 deg/s range, 16.4 raw counts = 1 deg/s
const float DT = 1.0 / 8000; // seconds between reads (125 us)
float biasX = 0, biasY = 0, biasZ = 0; // what the gyro reads sitting still, measured in setup
QueueHandle_t q; // mailbox between the two tasks. carries 3 floats: roll, pitch, yaw
TaskHandle_t gyroHandle; // a name tag for gyroTask, so the timer interrupt knows which task to wake
hw_timer_t *timer; // the esp32 hardware timer that sets our 8 khz beat

// stats, so we can check we really are hitting 8 khz. gyroTask writes them, printTask reads + resets them once a second
volatile uint32_t readsThisSecond = 0; // how many reads happened
volatile uint32_t missedThisSecond = 0; // how many timer beats went by while gyroTask was still busy (should be 0)
volatile uint32_t slowestReadUs = 0; // longest time one read + math took, in us. must stay well under 125

// runs every 125 us. interrupts have to be tiny, so all it does is wake gyroTask.
// IRAM_ATTR keeps this function in fast internal ram so it runs without waiting on flash
void IRAM_ATTR onTimer() {
  BaseType_t wokeSomething = pdFALSE;
  vTaskNotifyGiveFromISR(gyroHandle, &wokeSomething); // add 1 to gyroTask's "wake up" counter
  portYIELD_FROM_ISR(wokeSomething); // if gyroTask should run now, switch to it straight away instead of at the next tick
}

void gyroTask(void *param) {
  uint8_t b[6]; // raw bytes from one read: x high, x low, y high, y low, z high, z low
  float roll = 0, pitch = 0, yaw = 0; // degrees. 0,0,0 = however the board was sitting when it powered on
  int count = 0;

  while (true) {
    // sleep until the timer pokes us. returns how many pokes piled up: normally 1. more than 1 = we were too slow
    uint32_t pokes = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (pokes > 1) missedThisSecond += pokes - 1;
    int64_t start = esp_timer_get_time(); // microseconds since boot, to time this read

    // read: grab the 6 gyro bytes
    SPI.beginTransaction(SPISettings(10000000, MSBFIRST, SPI_MODE3)); // 10mhz clock now (was 1mhz), 1mhz alone would eat ~60 of our 125 us
    digitalWrite(CS, LOW); // start convo w imu
    SPI.transfer(0x25 | 0x80); // read (0x80) starting at 0x25 (GYRO_DATA_X1)
    for (int i = 0; i < 6; i++) b[i] = SPI.transfer(0x00); // 6 blank bytes to clock out x, y, z
    digitalWrite(CS, HIGH); // end convo w imu
    SPI.endTransaction();

    // parse: bytes -> deg/s, bias removed
    float gx = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_DPS - biasX;
    float gy = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_DPS - biasY;
    float gz = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_DPS - biasZ;

    // integrate: rate (deg/s) * time (s) = how many degrees we turned since the last read. add it on
    roll += gx * DT;  // rotation around x
    pitch += gy * DT; // rotation around y
    yaw += gz * DT;   // rotation around z
    // note: treating the 3 axes separately like this is only accurate for small or one-axis-at-a-time rotations.
    // tilt a lot on two axes at once and the cube will start to disagree with the board. fine for a first look

    count++;
    if (count == 80) { // every 80th read = 100 times a second, smooth enough for the cube
      float angles[3] = {roll, pitch, yaw};
      xQueueOverwrite(q, angles); // drop the latest angles in the mailbox, replacing any unread ones
      count = 0;
    }

    // stats
    readsThisSecond++;
    uint32_t took = esp_timer_get_time() - start;
    if (took > slowestReadUs) slowestReadUs = took;
  }
}

void printTask(void *param) {
  float angles[3];
  int64_t lastStats = esp_timer_get_time();

  while (true) {
    xQueueReceive(q, angles, portMAX_DELAY); // sleep until angles show up

    // print: one line per update, comma separated, so the laptop script can split it easily
    Serial.printf("%.2f,%.2f,%.2f\n", angles[0], angles[1], angles[2]);

    // once a second, print the rate check. the viewer ignores this line since it isn't 3 numbers
    if (esp_timer_get_time() - lastStats >= 1000000) {
      Serial.printf("rate: %lu reads/s, missed: %lu, slowest read: %lu us\n", readsThisSecond, missedThisSecond, slowestReadUs);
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
  SPI.begin(12, 13, 11, CS); // config wire setup (sck, miso, mosi, cs)
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH); // high on cs wire means imu is not listening

  // set the gyro's output rate to 8 khz
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3)); // setup writes can stay slow, they only happen once
  digitalWrite(CS, LOW);
  SPI.transfer(0x4F); // register 0x4F is GYRO_CONFIG0. top bit 0 = write
  SPI.transfer(0x03); // top 3 bits 000 = +-2000 deg/s (same as default), bottom 4 bits 0011 = 8 khz
  digitalWrite(CS, HIGH);
  SPI.endTransaction();

  // turn the gyro on. it starts off by default
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x4E); // register 0x4E is PWR_MGMT0
  SPI.transfer(0x0C); // 0x0C = gyro on in low noise mode, accel off
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  delay(100); // gyro needs time to spin up

  // measure the bias: average 500 readings while the board is held still (about 1 second)
  // without this, the cube spins on its own even when the board is sitting on the table
  Serial.println("calibrating, keep the board still...");
  float sumX = 0, sumY = 0, sumZ = 0;
  uint8_t b[6];
  for (int i = 0; i < 500; i++) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x25 | 0x80); // same read as in gyroTask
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

  q = xQueueCreate(1, sizeof(float) * 3); // mailbox with room for 1 set of 3 floats

  // start the tasks: (function, name, stack size in bytes, param, priority, handle, core)
  // gyroTask fills in gyroHandle so the timer knows who to wake
  xTaskCreatePinnedToCore(printTask, "print", 4096, NULL, 1, NULL, 0);
  xTaskCreatePinnedToCore(gyroTask, "gyro", 4096, NULL, 4, &gyroHandle, 1);

  // start the 8 khz beat. the timer counts at 1 mhz (1 count = 1 us), and fires onTimer every 125 counts, forever
  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTimer);
  timerAlarm(timer, 125, true, 0); // (timer, fire at count 125, start over after firing, 0 = repeat forever)
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000)); // loop() is a task too. nothing to do here, so sleep
}
