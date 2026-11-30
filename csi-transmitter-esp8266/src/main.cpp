#include <ESP8266WiFi.h>

#define AP_SSID "CSI-Sensor"
#define AP_PASS "csi-sensor-2026"
#define AP_CH   6

void setup() {
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  WiFi.setPhyMode(WIFI_PHY_MODE_11N);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.setOutputPower(17);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, AP_CH, false, 1);
  Serial.printf("\nCSI transmitter %s: '%s' ch%d IP %s\n", ok ? "up" : "FAILED", AP_SSID, AP_CH,
                WiFi.softAPIP().toString().c_str());
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  bool client = WiFi.softAPgetStationNum() > 0;
  digitalWrite(LED_BUILTIN, client ? LOW : (millis() / 500) % 2);
  static uint32_t last = 0;
  if (millis() - last > 5000) { last = millis(); Serial.printf("sensor connected: %s\n", client ? "yes" : "no"); }
  delay(50);
}
