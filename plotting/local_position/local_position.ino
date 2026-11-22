// Where is the board in 3d space, using ONLY the accelerometer? sends "x,y,z" in meters so position_viewer.py can plot it.
//
// the math is just integrating twice, starting from 0:
//   acceleration (m/s^2)  --add up over time-->  velocity (m/s)  --add up over time-->  position (m)
//   v = v + a * dt
//   p = p + v * dt
// wherever the board is at boot is the origin (0,0,0), and it starts still, so velocity starts at 0 too (the +C's are 0).
//
// gravity: the accelerometer always feels ~1 g of gravity, even sitting still. if we integrated that, the board
// would "fall" 5 m in the first second. so at boot we measure what it reads sitting still and subtract that
// from every reading, leaving only the acceleration from us moving it.
//
// this WILL drift, and fast. any tiny error in a gets added into v every read, and v gets added into p, so the
// error in position grows with time squared. also, tilting the board moves gravity onto a different axis, which looks
// exactly like accelerating sideways. (fixing that needs the gyro to know how the board is tilted.) this sketch is to see that happen.

#include <SPI.h>
const int CS = 10;
const float LSB_PER_G = 2048; // at the default +-16 g range, 2048 raw counts = 1 g
const float G = 9.81; // 1 g in m/s^2
float restX = 0, restY = 0, restZ = 0; // what the accel reads sitting still at boot (gravity + the sensor's own offset), in g
float vx = 0, vy = 0, vz = 0; // velocity, m/s. starts at 0 (board is still at boot)
float px = 0, py = 0, pz = 0; // position, m. starts at 0 (boot position is the origin)
uint32_t last; // time of the previous read, in microseconds
int count = 0;
uint8_t b[6]; // 6 bytes from the imu: x high, x low, y high, y low, z high, z low

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity
  SPI.begin(12, 13, 11, CS); // config wire setup (sck, miso, mosi, cs)
  pinMode(CS, OUTPUT);
  digitalWrite(CS, HIGH); // high on cs wire means imu is not listening

  // turn the accelerometer on. it starts off by default
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x4E); // register 0x4E is PWR_MGMT0. top bit 0 = write
  SPI.transfer(0x03); // 0x03 = accel on in low noise mode, gyro off
  digitalWrite(CS, HIGH);
  SPI.endTransaction();
  delay(100); // give the accel time to start up

  // measure the rest reading: average 500 reads while the board sits still (about 1 second)
  Serial.println("zeroing, keep the board still...");
  float sumX = 0, sumY = 0, sumZ = 0;
  for (int i = 0; i < 500; i++) {
    SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
    digitalWrite(CS, LOW);
    SPI.transfer(0x1F | 0x80); // read starting at 0x1F (ACCEL_DATA_X1)
    for (int j = 0; j < 6; j++) b[j] = SPI.transfer(0x00);
    digitalWrite(CS, HIGH);
    SPI.endTransaction();
    sumX += (int16_t)((b[0] << 8) | b[1]) / LSB_PER_G;
    sumY += (int16_t)((b[2] << 8) | b[3]) / LSB_PER_G;
    sumZ += (int16_t)((b[4] << 8) | b[5]) / LSB_PER_G;
    delay(2);
  }
  restX = sumX / 500;
  restY = sumY / 500;
  restZ = sumZ / 500;
  Serial.printf("rest: %.3f %.3f %.3f g\n", restX, restY, restZ); // the viewer skips this line since it's not 3 numbers

  last = micros(); // start the clock. position and velocity are 0 right now
}

void loop() {
  // time since the last read, in seconds. measured, not assumed, so slow prints don't throw off the math
  uint32_t now = micros();
  float dt = (now - last) / 1000000.0;
  last = now;

  // read: grab the 6 accel bytes
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE3));
  digitalWrite(CS, LOW);
  SPI.transfer(0x1F | 0x80);
  for (int j = 0; j < 6; j++) b[j] = SPI.transfer(0x00);
  digitalWrite(CS, HIGH);
  SPI.endTransaction();

  // parse: bytes -> g, exactly as the datasheet says
  float ax = (int16_t)((b[0] << 8) | b[1]) / LSB_PER_G;
  float ay = (int16_t)((b[2] << 8) | b[3]) / LSB_PER_G;
  float az = (int16_t)((b[4] << 8) | b[5]) / LSB_PER_G;

  // remove the rest reading (gravity), then g -> m/s^2. what's left is the acceleration from moving the board
  ax = (ax - restX) * G;
  ay = (ay - restY) * G;
  az = (az - restZ) * G;

  // integrate once: acceleration -> velocity
  vx += ax * dt;
  vy += ay * dt;
  vz += az * dt;

  // integrate twice: velocity -> position
  px += vx * dt;
  py += vy * dt;
  pz += vz * dt;

  count++;
  if (count == 10) { // every 10th read = about 100 times a second
    Serial.printf("%.4f,%.4f,%.4f\n", px, py, pz);
    count = 0;
  }
  delay(1); // about 1000 reads a second, matching the accel's default output rate
}
