// Sending side of the radio link: the controller. reads the sticks and broadcasts them, starts the moment it gets power.
// uses esp-now: the esp's own short-packet radio mode, no router or wifi network needed. same antenna as wifi/bluetooth.
// sends a packet every 1 ms (1000/s, about what fast drone radio links do): a tag nobody else would send ("CUDRONE7"),
// a counter that goes up every packet (so the listener can spot lost ones), and 8 channels of control values.
// listen.ino on the flight controller esp catches them.
//
// the flight controller loop runs at 8 khz but it doesn't need a new command every loop, it just uses the newest one.
// 1000/s means the command it's using is never more than ~1 ms old.
//
// channels go out as finished commands in the standard rc range (what every real receiver gives betaflight):
//   1000 = stick all the way one way, 1500 = center, 2000 = all the way the other way
//   ch[0] throttle (pot)   ch[1] roll (joystick x)   ch[2] pitch (joystick y)   ch[3] yaw (nothing yet, 1500)
//   ch[4] arm (1000 disarmed, 2000 armed)   ch[5] button as is (1000 up, 2000 held)   ch[6]-ch[7] spare (1500)
// arming: click the joystick button with the throttle all the way down. click again (any throttle) = disarm.
// so you can't arm with the pot left up and have it jump. the flight controller checks the same thing again on its end
// so the flight controller never needs to know how the sticks are wired. the calibration lives here.
//
// calibration (saved in the esp's flash, survives power off). serial monitor at 115200, line ending "Newline":
//   cal      2 s hands off (learns where center is), then 10 s move everything to every end, then saves
//   w        watch: 10x a second, raw readings next to what's being sent. w again to stop
//   flip x   / flip y / flip t    reverse an axis (stick right should be roll > 1500, stick forward pitch > 1500,
//                                 pot up throttle > 1000). saved too
// ANALOG PINS MUST BE GPIO 1-10 (adc1). gpio 11-20 (adc2) don't read while the radio is on.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h> // small key/value storage in the esp's flash

const int CHANNEL = 11;          // wifi channel, both sides the same. 11 was the least crowded in the makerspace
const uint32_t PERIOD_US = 1000; // one packet every 1000 us = 1000 a second
uint8_t everyone[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; // broadcast address: any esp listening gets it

// the controls' pins (gpio numbers, not header positions)
const int POT_PIN = 4;
const int JOY_X_PIN = 5;
const int JOY_Y_PIN = 6;
const int JOY_BTN_PIN = 9; // joystick SW. button to GND, uses the internal pullup. (not 3/46: strapping pins, can stop it booting)

const float DEADBAND = 0.04; // the middle 4% of each joystick axis counts as dead center (they never rest at exactly the same spot)
const float SMOOTH = 0.24;   // lowpass on the raw readings, ~50 hz at 1000 reads/s. takes the adc fuzz off without adding lag you'd feel

struct __attribute__((packed)) Packet { // packed = no hidden gaps, so both esps agree byte for byte
  char tag[8];    // "CUDRONE7", so the listener ignores anything that isn't us
  uint32_t count; // goes up by 1 every packet
  uint16_t ch[8]; // the controls, see top
};
Packet p = {{'C', 'U', 'D', 'R', 'O', 'N', 'E', '7'}, 0, {1000, 1500, 1500, 1500, 1000, 1000, 1500, 1500}};

// calibration: raw adc numbers. defaults = the whole 0-4095 range, center in the middle, until "cal" is run
int potMin = 0, potMax = 4095;
int xMin = 0, xMid = 2048, xMax = 4095;
int yMin = 0, yMid = 2048, yMax = 4095;
bool flipX = false, flipY = false, flipT = false;
Preferences prefs;

float rawPot = 0, rawX = 2048, rawY = 2048; // smoothed raw readings
bool watching = false;
bool armed = false;
bool wasPressed = false;
uint32_t lastClickMs = 0;
int calStage = 0;        // 0 = not calibrating, 1 = hands off (center), 2 = move everything (ends)
uint32_t calStartMs = 0;
float sumX = 0, sumY = 0;
int sumN = 0;

uint32_t lastSendUs = 0, lastPrintMs = 0, lastWatchMs = 0, lastShowMs = 0;
uint32_t rateShown = 0, failedShown = 0; // last second's counts, for the 10x a second line
uint32_t sentThisSecond = 0, failedThisSecond = 0;
char line[16];
int len = 0;

// joystick axis raw -> 1000..2000, with the center and dead zone
uint16_t axis(float raw, int lo, int mid, int hi, bool flip) {
  float v; // -1 to 1
  if (raw < mid) v = -(mid - raw) / (float)max(mid - lo, 1);
  else v = (raw - mid) / (float)max(hi - mid, 1);
  v = constrain(v, -1, 1);
  if (fabs(v) < DEADBAND) v = 0;
  else v = (v > 0) ? (v - DEADBAND) / (1 - DEADBAND) : (v + DEADBAND) / (1 - DEADBAND); // no jump at the edge of the dead zone
  if (flip) v = -v;
  return 1500 + v * 500;
}

void save() {
  prefs.putInt("potMin", potMin); prefs.putInt("potMax", potMax);
  prefs.putInt("xMin", xMin); prefs.putInt("xMid", xMid); prefs.putInt("xMax", xMax);
  prefs.putInt("yMin", yMin); prefs.putInt("yMid", yMid); prefs.putInt("yMax", yMax);
  prefs.putBool("flipX", flipX); prefs.putBool("flipY", flipY); prefs.putBool("flipT", flipT);
}

void printCal() {
  Serial.printf("cal: pot %d-%d   x %d / %d / %d   y %d / %d / %d   flipped:%s%s%s\n", potMin, potMax,
                xMin, xMid, xMax, yMin, yMid, yMax, flipX ? " x" : "", flipY ? " y" : "", flipT ? " t" : "");
}

void setup() {

  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0); // on the native usb port: never wait. with nobody reading, prints get dropped instead of stalling the sending
#endif
  delay(1000); // set baud rate, delay to add padding for connection sanity

  pinMode(JOY_BTN_PIN, INPUT_PULLUP);
  analogReadResolution(12); // 0-4095
  // 11 db = the pin reads the full 0-3.3 v range (default only goes to ~1 v)
  analogSetPinAttenuation(POT_PIN, ADC_11db);
  analogSetPinAttenuation(JOY_X_PIN, ADC_11db);
  analogSetPinAttenuation(JOY_Y_PIN, ADC_11db);

  // load the saved calibration (keeps the defaults above if there isn't one yet)
  prefs.begin("sticks", false);
  potMin = prefs.getInt("potMin", potMin); potMax = prefs.getInt("potMax", potMax);
  xMin = prefs.getInt("xMin", xMin); xMid = prefs.getInt("xMid", xMid); xMax = prefs.getInt("xMax", xMax);
  yMin = prefs.getInt("yMin", yMin); yMid = prefs.getInt("yMid", yMid); yMax = prefs.getInt("yMax", yMax);
  flipX = prefs.getBool("flipX", false); flipY = prefs.getBool("flipY", false); flipT = prefs.getBool("flipT", false);

  WiFi.mode(WIFI_STA); // radio on, not joining anything
  WiFi.setSleep(false); // radio stays awake. by default it naps to save power and misses packets while asleep
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  esp_now_init();
  // default is the slowest wifi speed (1 mbit, long preamble): each packet hogs the air ~1 ms and we can't keep up 1000/s.
  // 6 mbit = each packet takes ~0.1 ms. still a sturdy speed, slightly less range
  esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M);

  esp_now_peer_info_t peer = {}; // tell esp-now about the "everyone" address so we're allowed to send to it
  memcpy(peer.peer_addr, everyone, 6);
  peer.channel = CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  uint8_t me[6];
  esp_wifi_get_mac(WIFI_IF_STA, me); // this board's radio address
  char mac[18];
  snprintf(mac, sizeof(mac), "%02X:%02X:%02X:%02X:%02X:%02X", me[0], me[1], me[2], me[3], me[4], me[5]);
  Serial.printf("beacon up. my mac %s, channel %d\n", mac, CHANNEL);
  printCal();
  rawPot = analogRead(POT_PIN); rawX = analogRead(JOY_X_PIN); rawY = analogRead(JOY_Y_PIN); // start the smoothing from real values
  lastSendUs = micros();
}

void loop() {
  // typed commands
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < 15) line[len++] = c;
      continue;
    }
    line[len] = 0;
    len = 0;
    if (strcmp(line, "cal") == 0) {
      calStage = 1;
      calStartMs = millis();
      sumX = sumY = 0;
      sumN = 0;
      Serial.println("cal: HANDS OFF the joystick for 2 s (pot anywhere)...");
    } else if (strcmp(line, "w") == 0) {
      watching = !watching;
    } else if (strncmp(line, "flip ", 5) == 0) {
      if (line[5] == 'x') flipX = !flipX;
      if (line[5] == 'y') flipY = !flipY;
      if (line[5] == 't') flipT = !flipT;
      save();
      printCal();
    } else {
      Serial.println("commands: cal, w, flip x, flip y, flip t");
    }
  }

  // every 1 ms: read the controls, send one packet
  uint32_t now = micros();
  if (now - lastSendUs >= PERIOD_US) {
    lastSendUs += PERIOD_US;
    if (now - lastSendUs > 10 * PERIOD_US) lastSendUs = now; // fell way behind (shouldn't), don't try to catch up in a burst

    // read the controls, one reading each (~20 us each), then smooth: move a fraction SMOOTH toward the new reading
    rawPot += SMOOTH * (analogRead(POT_PIN) - rawPot);
    rawX += SMOOTH * (analogRead(JOY_X_PIN) - rawX);
    rawY += SMOOTH * (analogRead(JOY_Y_PIN) - rawY);
    bool pressed = !digitalRead(JOY_BTN_PIN);

    // calibrating: watch the readings instead of trusting the old numbers
    if (calStage == 1) { // hands off: average where the joystick rests
      sumX += rawX; sumY += rawY; sumN++;
      if (millis() - calStartMs >= 2000) {
        xMid = sumX / sumN; yMid = sumY / sumN;
        xMin = xMax = xMid; yMin = yMax = yMid;
        potMin = potMax = rawPot;
        calStage = 2;
        calStartMs = millis();
        Serial.println("cal: now 10 s, push the joystick to every edge and corner, turn the pot all the way both ways...");
      }
    } else if (calStage == 2) { // move everything: remember the furthest each one went
      xMin = min(xMin, (int)rawX); xMax = max(xMax, (int)rawX);
      yMin = min(yMin, (int)rawY); yMax = max(yMax, (int)rawY);
      potMin = min(potMin, (int)rawPot); potMax = max(potMax, (int)rawPot);
      if (millis() - calStartMs >= 10000) {
        calStage = 0;
        // shave 2% off each end so full stick reliably reaches 1000 / 2000
        potMin += (potMax - potMin) / 50; potMax -= (potMax - potMin) / 50;
        xMin += (xMid - xMin) / 50; xMax -= (xMax - xMid) / 50;
        yMin += (yMid - yMin) / 50; yMax -= (yMax - yMid) / 50;
        save();
        Serial.println("cal: done, saved");
        printCal();
      }
    }

    // raw -> 1000..2000. while calibrating, send center/low so nothing reads as a command
    if (calStage == 0) {
      float t = constrain((rawPot - potMin) / (float)max(potMax - potMin, 1), 0, 1);
      if (flipT) t = 1 - t;
      p.ch[0] = 1000 + t * 1000;
      p.ch[1] = axis(rawX, xMin, xMid, xMax, flipX);
      p.ch[2] = axis(rawY, yMin, yMid, yMax, flipY);
    } else {
      p.ch[0] = 1000; p.ch[1] = 1500; p.ch[2] = 1500;
    }
    p.ch[3] = 1500; // yaw: no control wired yet

    // arm toggle on each click (the moment it goes down). 200 ms lockout so one click doesn't bounce into two
    if (pressed && !wasPressed && millis() - lastClickMs > 200) {
      lastClickMs = millis();
      if (armed) {
        armed = false;
        Serial.println("DISARMED");
      } else if (p.ch[0] < 1050 && calStage == 0) {
        armed = true;
        Serial.println("ARMED");
      } else {
        Serial.println("not arming: throttle has to be all the way down");
      }
    }
    wasPressed = pressed;
    p.ch[4] = armed ? 2000 : 1000;
    p.ch[5] = pressed ? 2000 : 1000;

    p.count++;
    if (esp_now_send(everyone, (uint8_t *)&p, sizeof(p)) == ESP_OK) sentThisSecond++; // fire and forget, broadcasts get no ack
    else failedThisSecond++; // radio's queue was full, that packet never left
  }

  // watch mode: raw next to sent, 10x a second
  if (watching && millis() - lastWatchMs >= 100) {
    lastWatchMs = millis();
    Serial.printf("raw pot %4d x %4d y %4d   ->   thr %4u  roll %4u  pitch %4u  %s\n",
                  (int)rawPot, (int)rawX, (int)rawY, p.ch[0], p.ch[1], p.ch[2], armed ? "ARMED" : "disarmed");
  }

  // once a second, count how many went out
  if (millis() - lastPrintMs >= 1000) {
    lastPrintMs = millis();
    rateShown = sentThisSecond;
    failedShown = failedThisSecond;
    sentThisSecond = 0;
    failedThisSecond = 0;
  }

  // 10x a second, where every control is, 0 to 1 (0 = all the way one way, 0.5 = middle, 1 = all the way the other).
  // this is exactly what's being sent ((channel - 1000) / 1000), so it matches listen's screen on the flight controller.
  // (raw pin readings: type w)
  if (!watching && calStage == 0 && millis() - lastShowMs >= 100) {
    lastShowMs = millis();
    Serial.printf("thr %.3f   roll %.3f   pitch %.3f   yaw %.3f   %s   button %d   |  %lu/s sent, %lu failed\n",
                  (p.ch[0] - 1000) / 1000.0, (p.ch[1] - 1000) / 1000.0, (p.ch[2] - 1000) / 1000.0, (p.ch[3] - 1000) / 1000.0,
                  armed ? "ARMED" : "disarmed", p.ch[5] > 1500 ? 1 : 0, rateShown, failedShown);
  }
}
