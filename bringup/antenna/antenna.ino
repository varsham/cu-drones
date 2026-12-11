// Checking the esp's built in antenna (the squiggly trace / little block at the end of the board) works.
// wifi and bluetooth share that one antenna, so if wifi can hear networks, the antenna is fine.
// every 5 s: scan all wifi channels, print every network it hears and how loud (rssi).
//
// rssi is in dBm, closer to 0 = louder. roughly: -30 right next to the router, -60 good, -80 weak, -90 barely.
// pass: it lists the networks your phone sees, and the strongest one is around -40 to -70.
// try: cover the antenna end with your hand, or turn it away. the numbers should drop ~5-15. that's the antenna doing it.
// nothing found at all = antenna/rf problem (or you're in a faraday cage).

#include <WiFi.h>

void setup() {

  Serial.begin(115200);
  delay(1000); // set baud rate, delay to add padding for connection sanity
  WiFi.mode(WIFI_STA); // listen only, we don't join anything
  WiFi.disconnect();
  Serial.println("scanning every 5 s...");
}

void loop() {
  int n = WiFi.scanNetworks(); // takes ~2 s, hops through every channel listening
  Serial.printf("\nheard %d networks\n", n);
  for (int i = 0; i < n; i++) { // comes back sorted loudest first
    Serial.printf("%4d dBm  ch %2d  %s\n", WiFi.RSSI(i), WiFi.channel(i), WiFi.SSID(i).c_str());
  }
  WiFi.scanDelete(); // free the list
  delay(5000);
}
