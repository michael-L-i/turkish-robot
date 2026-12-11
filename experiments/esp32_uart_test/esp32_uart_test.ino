// Sends fake distance readings to the Nucleo over UART2 (GPIO17 TX), 20 Hz,
// as "D:<mm>\n". Stands in for the ESP-NOW receiver until the hand unit exists.
static const int TX_PIN = 17;
static const int RX_PIN = 16;  // unused, left unconnected

void setup()
{
    Serial.begin(115200);
    Serial2.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
}

void loop()
{
    static uint32_t count = 0;
    int mm = 100 + (count % 400);  // sawtooth 100..499
    Serial2.printf("D:%d\n", mm);
    Serial.printf("sent D:%d\n", mm);
    count++;
    delay(50);
}
