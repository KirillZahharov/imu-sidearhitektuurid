/*
 * ESP-NOW vastuvõtja püsivara (ESP32-S3).
 *
 * Võtab andurimoodulitelt vastu ESP-NOW paketid ja edastab need muutmata
 * kujul USB kaudu arvutisse. Kontrollitakse ainult paketi pikkust ja
 * algusmärki; kontrollsumma kontrollib ja saabumisaja lisab sild.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "bomsh_packet.h"

// Ruuteri Wi-Fi kanal. Andurid töötavad ruuteri kanalil, seega peab
// vastuvõtja kuulama sama kanalit (ruuteris fikseeritud kanal 6).
#define WIFI_CHANNEL 6

static void haltWithReason(const char *reason) {
  uint32_t lastPrint = 0;
  while (true) {
    uint32_t now = millis();
    if (now - lastPrint >= 1000) {
      lastPrint = now;
      Serial.print("[boot] HALT: ");
      Serial.println(reason);
    }
    delay(50);
  }
}

// Arduino-ESP32 2.x tuuma vastuvõtufunktsiooni kuju (MAC, andmed, pikkus).
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len) {
  (void)mac;
  if (len != (int)BOMSH_PACKET_SIZE) return;
  if (data[0] != BOMSH_MAGIC) return;
  Serial.write(data, BOMSH_PACKET_SIZE);
}

void setup() {
  Serial.begin(921600);
  delay(300);

  Serial.println("[boot] vastuvõtja käivitub");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  // Kanal fikseeritakse ilma ruuteriga ühendumata.
  if (esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
    Serial.printf("[boot] kanali %d seadmine ebaõnnestus\n", WIFI_CHANNEL);
  }

  // See MAC-aadress peab olema andurimooduli püsivaras (RECEIVER_MAC).
  Serial.print("[boot] MAC: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    haltWithReason("esp_now_init() ebaõnnestus");
  }
  esp_now_register_recv_cb(onEspNowRecv);

  // Edasi saadetakse jadaporti ainult binaarseid pakette.
  Serial.println("[boot] ESP-NOW valmis");
}

void loop() {
  delay(20);  // kogu töö toimub onEspNowRecv() sees
}
