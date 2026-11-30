// CSI transmitter: a private WiFi hotspot for the ESP32-S3 presence sensor.
// The S3 joins it and pings it 50x/s; every reply gives the S3 a fresh CSI reading.
// Place this board on the opposite side of the room from the S3.
#include <ESP8266WiFi.h>

#define AP_SSID "CSI-Sensor"
#define AP_PASS "csi-sensor-2026"
#define AP_CH   6

void setup() {
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setPhyMode(WIFI_PHY_MODE_11N);        // OFDM frames -> rich CSI
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setOutputPower(17);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CH, false, 1);   // 1 client: the S3
  Serial.printf("\nCSI transmitter %s: '%s' ch%d IP %s\n", ok ? "up" : "FAILED", AP_SSID, AP_CH,
                WiFi.softAPIP().toString().c_str());
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  // LED on = sensor connected, slow blink = waiting for the sensor
  bool client = WiFi.softAPgetStationNum() > 0;
  digitalWrite(LED_BUILTIN, client ? LOW : (millis() / 500) % 2);
  static uint32_t last = 0;
  if (millis() - last > 5000) { last = millis(); Serial.printf("sensor connected: %s\n", client ? "yes" : "no"); }
  delay(50);
}
