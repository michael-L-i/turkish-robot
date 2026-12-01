// Base unit: receives distance packets over ESP-NOW and forwards them to the
// Nucleo on UART2 (GPIO17 TX) as "D:<mm>\n". GPIO16 (RX) is unused.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_mac.h>
#include <esp_wifi.h>

static const int TX_PIN = 17;
static const int RX_PIN = 16;

// Must match the hand unit.
static const uint8_t CHANNEL = 11;

struct __attribute__((packed)) Packet {
  uint32_t seq;
  uint16_t mm;  // 0xFFFF = no valid reading
};

static volatile uint32_t lastSeq = 0;
static volatile uint32_t received = 0;
static char info[64];

void onReceive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (len != sizeof(Packet)) return;
  Packet p;
  memcpy(&p, data, sizeof(p));
  lastSeq = p.seq;
  received++;
  if (p.mm != 0xFFFF) Serial2.printf("D:%u\n", p.mm);
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, RX_PIN, TX_PIN);
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(CHANNEL, WIFI_SECOND_CHAN_NONE);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  uint8_t channel; wifi_second_chan_t second;
  esp_wifi_get_channel(&channel, &second);
  snprintf(info, sizeof(info), "MAC %02x:%02x:%02x:%02x:%02x:%02x channel %u",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], channel);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_register_recv_cb(onReceive);
}

void loop() {
  static uint32_t lastCount = 0;
  delay(1000);
  Serial.printf("%s packets/s %lu, last seq %lu\n", info, (unsigned long)(received - lastCount), (unsigned long)lastSeq);
  lastCount = received;
}
