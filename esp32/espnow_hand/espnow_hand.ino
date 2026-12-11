// Hand unit: reads the VL53L1X on the STEMMA QT port (Wire1) and sends each
// reading to the base receiver over ESP-NOW at about 20 Hz.
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Adafruit_VL53L1X.h>

// Receiver (ESP32-WROOM-32E) MAC.
static const uint8_t RECEIVER_MAC[6] = {0x4c, 0xc3, 0x82, 0x15, 0xc9, 0xc0};

// While no sensor is attached, send a sawtooth so the link can be tested.
// Set to false for real use: a missing sensor then sends "no reading".
static const bool SIMULATE_IF_NO_SENSOR = true;

// Must match the receiver (its default).
static const uint8_t CHANNEL = 11;

// Sent when the sensor sees nothing in range.
static const uint16_t FAR_MM = 4000;

static const int SDA1_PIN = 41;
static const int SCL1_PIN = 40;

struct __attribute__((packed)) Packet
{
    uint32_t seq;
    uint16_t mm;  // 0xFFFF = no valid reading
};

Adafruit_VL53L1X sensor(-1, -1);
bool haveSensor = false;
uint32_t seq = 0;
volatile uint32_t sentOk = 0;
volatile uint32_t sentFail = 0;

void onSent(const wifi_tx_info_t *info, esp_now_send_status_t status)
{
    if (status == ESP_NOW_SEND_SUCCESS)
        sentOk++;
    else
        sentFail++;
}

void setup()
{
    Serial.begin(115200);
    Wire1.begin(SDA1_PIN, SCL1_PIN);
    Wire1.setClock(400000);
    if (sensor.begin(0x29, &Wire1))
    {
        sensor.setTimingBudget(50);
        sensor.startRanging();
        haveSensor = true;
        Serial.println("VL53L1X found");
    }
    else
    {
        Serial.println("VL53L1X not found");
    }

    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW init failed");
        return;
    }
    esp_now_register_send_cb(onSent);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, RECEIVER_MAC, 6);
    peer.channel = CHANNEL;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK)
        Serial.println("add peer failed");
}

void loop()
{
    Packet p = {seq++, 0xFFFF};
    if (haveSensor)
    {
        if (sensor.dataReady())
        {
            int16_t d = sensor.distance();
            sensor.clearInterrupt();
            p.mm = d >= 0 ? d : FAR_MM;  // nothing in range counts as far, not as a fault
        }
        else
        {
            delay(5);
            return;
        }
    }
    else if (SIMULATE_IF_NO_SENSOR)
    {
        p.mm = 100 + (p.seq % 400);
    }
    esp_now_send(RECEIVER_MAC, (uint8_t *)&p, sizeof(p));
    if (Serial)  // skip when no computer is attached, e.g. on battery
        Serial.printf("seq %lu mm %u ok %lu fail %lu\n", (unsigned long)p.seq, p.mm,
                      (unsigned long)sentOk, (unsigned long)sentFail);
    delay(50);
}
