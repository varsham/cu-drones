// Reading acceleration (in g) from the IMU's accelerometer.
// datasheet (ICM-42688-P, DS-000347): https://invensense.tdk.com/en-us/download-resource/ds-000347-icm-42688-p-datasheet
// register addresses and the 2048 sensitivity below all come from it
//
// the accelerometer feels gravity. sitting still and flat, one axis should read ~1 g (or -1 g if upside down)
// and the other two ~0. tilt the board and that 1 g moves between the axes.

#include <SPI.h>
const int CS = 10;
const float LSB_PER_G = 2048; // the accel gives raw counts. at the default +-16 g range, 2048 counts = 1 g
uint8_t b[6]; // 6 bytes from the imu: x high, x low, y high, y low, z high, z low

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity
  SPI.begin(12, 13, 11, CS); // config wire setup (sck, miso, mosi, cs)
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH); // high on cs wire means imu is not listening

  // turn the accelerometer on. it starts off by default
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3)); // 1mhz clock, msb first, mode 3
  digitalWrite(CS, LOW); // start convo w imu
  SPI.transfer(0x4E); // register 0x4E is PWR_MGMT0. top bit is 0, so this is a write
  SPI.transfer(0x03); // 0x03 = accel on in low noise mode (bottom 2 bits = 11), gyro off
  digitalWrite(CS, HIGH); // end convo w imu
  SPI.endTransaction();
  delay(100); // give the accel time to start up
}

void loop() {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x1F | 0x80); // read starting at 0x1F (ACCEL_DATA_X1). the imu moves to the next register for every extra byte
  for (int j = 0; j < 6; j++) b[j] = SPI.transfer(0x00); // 6 blank bytes to clock out x, y, z (2 bytes each)
  digitalWrite(CS, HIGH);
  SPI.endTransaction();

  float ax = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_G; // glue high + low byte into one signed number, then convert to g
  float ay = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_G;
  float az = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_G;

  Serial.printf("ax:%.3f ay:%.3f az:%.3f g\n", ax, ay, az);
  delay(10); // about 100 readings a second, slow enough to print every one
}
