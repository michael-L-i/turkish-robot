// Radio sanity check: lists nearby Wi-Fi networks. A board that sees none has a dead receiver.
#include <WiFi.h>

void setup()
{
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
}

void loop()
{
    int n = WiFi.scanNetworks();
    Serial.printf("SCAN found %d networks\n", n);
    for (int i = 0; i < n && i < 3; i++)
        Serial.printf("  %s ch%d %d dBm\n", WiFi.SSID(i).c_str(), WiFi.channel(i), WiFi.RSSI(i));
    delay(1500);
}
