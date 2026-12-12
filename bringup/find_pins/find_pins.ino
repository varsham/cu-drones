// Figuring out which imu pin is which when the board's labels are unreadable.
// wire 3V3 and GND properly first (those you work out by hand). then put GPIO 10, 11, 12, 13 on the imu's
// 4 other pins in ANY order. this tries all 24 ways those 4 could be (clock, data out, data in, chip select),
// asks WHO_AM_I each time, and prints the one that answers 0x47 (the icm-42688-p's id).
//
// it wiggles the pins by hand (bit-banging) instead of using the SPI library, so swapping pins around is easy.
// slow on purpose (~100 khz), the wires don't matter at that speed.
// a wrong guess can briefly drive a pin the imu is also driving. it's for microseconds at 3.3 v, harmless.

const int CANDIDATES[4] = {10, 11, 12, 13};

// one WHO_AM_I read in spi mode 3: clock rests high, we change data on the falling edge, both sides read on the rising edge
uint8_t whoAmI(int cs, int sck, int mosi, int miso) {
  pinMode(cs, OUTPUT);
  pinMode(sck, OUTPUT);
  pinMode(mosi, OUTPUT);
  pinMode(miso, INPUT_PULLUP); // pullup: if nothing drives it we read 0xFF, not random junk
  digitalWrite(cs, HIGH);
  digitalWrite(sck, HIGH);
  delay(2);

  digitalWrite(cs, LOW); // start convo
  uint8_t out = 0x75 | 0x80; // read (0x80) register 0x75 (WHO_AM_I)
  for (int i = 7; i >= 0; i--) { // send it, top bit first
    digitalWrite(sck, LOW);
    digitalWrite(mosi, (out >> i) & 1);
    delayMicroseconds(5);
    digitalWrite(sck, HIGH);
    delayMicroseconds(5);
  }
  uint8_t in = 0;
  for (int i = 7; i >= 0; i--) { // 8 more ticks to clock the answer back
    digitalWrite(sck, LOW);
    delayMicroseconds(5);
    digitalWrite(sck, HIGH);
    in |= digitalRead(miso) << i;
    delayMicroseconds(5);
  }
  digitalWrite(cs, HIGH); // end convo

  for (int k = 0; k < 4; k++) pinMode(CANDIDATES[k], INPUT); // let go of everything before the next guess
  delay(2);
  return in;
}

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity
  Serial.println("trying all 24 pin orders...");

  int found = 0;
  // every way to hand out the 4 pins: a = cs, b = sck, c = mosi, d = miso (indexes into CANDIDATES)
  for (int a = 0; a < 4; a++)
    for (int b = 0; b < 4; b++)
      for (int c = 0; c < 4; c++)
        for (int d = 0; d < 4; d++) {
          if (a == b || a == c || a == d || b == c || b == d || c == d) continue; // each pin used once
          int cs = CANDIDATES[a], sck = CANDIDATES[b], mosi = CANDIDATES[c], miso = CANDIDATES[d];
          uint8_t id = whoAmI(cs, sck, mosi, miso);
          Serial.printf("cs %d  sck %d  mosi %d  miso %d  ->  0x%02X%s\n", cs, sck, mosi, miso, id, id == 0x47 ? "   <-- FOUND" : "");
          if (id == 0x47) found++;
        }

  if (found) Serial.println("\ndone. the FOUND line says which esp pin each imu pin is on. move wires so it's cs 10, sck 12, mosi 11, miso 13");
  else Serial.println("\nnothing answered 0x47. check 3V3/GND, try other imu pins, or power cycle and run again");
}

void loop() {
}
