// Base unit: receives distance packets over ESP-NOW and forwards them to the
// Nucleo as "D:<mm>\n" on UART0 (the pin labeled TXD0, GPIO1), which is also the
// USB serial. Set DEBUG_STATUS to print a status line each second on the same
// port (the Nucleo counts those as bad lines, so leave it off in normal use).
#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <esp_wifi.h>

static const bool DEBUG_STATUS = false;

// Must match the hand unit.
static const uint8_t CHANNEL = 11;

struct __attribute__((packed)) Packet
{
    uint32_t seq;
    uint16_t mm;  // 0xFFFF = no valid reading
};

static volatile uint32_t lastSeq = 0;
static volatile uint32_t received = 0;
static char info[64];

void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len != sizeof(Packet))
        return;
    Packet p;
    memcpy(&p, data, sizeof(p));
    lastSeq = p.seq;
    received++;
    if (p.mm != 0xFFFF)
        Serial.printf("D:%u\n", p.mm);
}

void setup()
{
    Serial.begin(115200);
    WiFi.mode(WIFI_STA);
    esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    uint8_t channel;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&channel, &second);
    snprintf(info, sizeof(info), "MAC %02x:%02x:%02x:%02x:%02x:%02x channel %u", mac[0], mac[1],
             mac[2], mac[3], mac[4], mac[5], channel);
    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW init failed");
        return;
    }
    esp_now_register_recv_cb(onReceive);
}

void loop()
{
    static uint32_t lastCount = 0;
    delay(1000);
    if (DEBUG_STATUS)
        Serial.printf("%s packets/s %lu, last seq %lu\n", info,
                      (unsigned long)(received - lastCount), (unsigned long)lastSeq);
    lastCount = received;
}
