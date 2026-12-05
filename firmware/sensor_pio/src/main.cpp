/*
 * Andurimooduli püsivara (XIAO ESP32-S3 + BNO086).
 *
 * Loeb anduri orientatsiooni (Game Rotation Vector, kvaternioon), koostab
 * 36-baidise paketi (bomsh_packet.h) ja saadab selle valitud
 * sidearhitektuuri kaudu: ESP-NOW, UDP, TCP või MQTT (QoS 0 / QoS 1).
 * Iga paketi koopia saadetakse lisaks USB kaudu arvutisse (USB-võrdluskanal).
 *
 * USB kaudu saab saata käske:
 *   ch <N>        - vahetab sidearhitektuuri (bomsh_channel_t)
 *   replay on/off - lülitab salvestatud liigutuse taasesituse sisse/välja
 *
 * SENSOR_ID tuleb failist platformio.ini (env:sensor1 / env:sensor2).
 * Wi-Fi nimi ja parool on failis include/secrets.h (vt secrets_example.h).
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <MQTT.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <LittleFS.h>
#include "bomsh_packet.h"
#include "secrets.h"  // WIFI_SSID, WIFI_PASSWORD

// =======================================================================
//  Seaded
// =======================================================================

#ifndef SENSOR_ID
#define SENSOR_ID 1
#endif

#define BNO08X_I2C_ADDR          0x4B
#define PIN_I2C_SDA              5   // D4
#define PIN_I2C_SCL              6   // D5
#define PIN_BATT_ADC             1   // D0
#define PIN_LED_R                4   // D3
#define PIN_LED_G                2   // D1
#define PIN_LED_B                3   // D2

// Aku pinge teisendustegur (ADC lugem -> volt), määratud multimeetriga.
#define BATTERY_CALIBRATION_FACTOR 0.0017797f

#define SAMPLE_RATE_HZ           100
#define SEND_INTERVAL_MS         (1000 / SAMPLE_RATE_HZ)  // tsükli samm 10 ms
#define BATTERY_UPDATE_MS        5000
#define SERIAL_BAUD              921600

// Ooteaeg pärast anduri käivitumist enne põhitsükli algust.
#define POST_BNO_READY_SETTLE_MS 2000

// ESP-NOW vastuvõtja MAC-aadress.
static uint8_t RECEIVER_MAC[6] = {0x1C, 0xDB, 0xD4, 0x75, 0x27, 0x0C};

// Silla arvuti IP-aadress ja pordid. Ruuteri Wi-Fi kanal peab olema
// fikseeritud, sest ESP-NOW kasutab sama kanalit, millel on Wi-Fi ühendus.
#define BRIDGE_PC_IP             "192.168.88.12"
#define BRIDGE_UDP_PORT          5005
#define BRIDGE_TCP_PORT          5006

// MQTT vahendusserver (Mosquitto) töötab silla arvutis.
#define MQTT_TOPIC               "bomsh/sensor"
#define MQTT_HOST                "192.168.88.12"
#define MQTT_PORT                1883

// =======================================================================
//  Globaalne olek
// =======================================================================

BNO08x myIMU;

static WiFiUDP    g_udp;
static WiFiClient g_tcpClient;
static WiFiClient g_mqttNetClient;
static MQTTClient g_mqttClient(256);

static volatile bomsh_channel_t g_activeChannel = BOMSH_CH_ESPNOW;
static volatile bool            g_replayMode    = false;
static uint32_t                 g_packetId      = 0;

// =======================================================================
//  RGB-LED: värv näitab valitud sidearhitektuuri
// =======================================================================

static void setLed(uint8_t r, uint8_t g, uint8_t b) {
  // Ühise anoodiga LED: 0 = täisheledus, 255 = väljas.
  analogWrite(PIN_LED_R, 255 - r);
  analogWrite(PIN_LED_G, 255 - g);
  analogWrite(PIN_LED_B, 255 - b);
}

static void blinkLedError() {
  setLed(255, 0, 0);
  delay(150);
  setLed(0, 0, 0);
  delay(150);
}

// Peatab töö ja kordab põhjust kord sekundis, kuni LED vilgub punaselt.
static void haltWithReason(const char *reason) {
  uint32_t lastPrint = 0;
  while (true) {
    uint32_t now = millis();
    if (now - lastPrint >= 1000) {
      lastPrint = now;
      Serial.print("[boot] HALT: ");
      Serial.println(reason);
    }
    blinkLedError();
  }
}

static void updateLed(uint32_t nowMs) {
  static uint32_t last = 0;
  if (nowMs - last < 250) return;
  last = nowMs;

  if (g_replayMode) { setLed(128, 0, 255); return; }  // lilla - taasesitus

  switch (g_activeChannel) {
    case BOMSH_CH_USB:           setLed(255, 255, 255); break;  // valge
    case BOMSH_CH_ESPNOW:        setLed(0, 255, 0);     break;  // roheline
    case BOMSH_CH_UDP:           setLed(0, 180, 255);   break;  // helesinine
    case BOMSH_CH_TCP:           setLed(0, 0, 255);     break;  // sinine
    case BOMSH_CH_MQTT_Q0_LOCAL:
    case BOMSH_CH_MQTT_Q1_LOCAL: setLed(255, 0, 255);   break;  // magenta
    default:                     setLed(255, 180, 0);   break;  // kollane
  }
}

// =======================================================================
//  Aku pinge: üks ADC lugem tsükli kohta, keskmine iga 5 s järel
// =======================================================================

static uint16_t readBatteryMv() {
  static uint32_t sum    = 0;
  static uint16_t count  = 0;
  static uint32_t lastMs = 0;
  static uint16_t lastMv = 0;

  sum += analogRead(PIN_BATT_ADC);
  count++;

  uint32_t nowMs = millis();
  if (nowMs - lastMs >= BATTERY_UPDATE_MS && count > 0) {
    float volts = ((float)sum / (float)count) * BATTERY_CALIBRATION_FACTOR;
    lastMv = (uint16_t)(volts * 1000.0f);
    sum = 0;
    count = 0;
    lastMs = nowMs;
  }
  return lastMv;
}

// =======================================================================
//  BNO086
// =======================================================================

static bool bnoInit() {
  // I2C töötab kiirusel 100 kHz; 400 kHz juures andur hangus.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  // Andur ei pruugi pärast toite sisselülitamist kohe vastata, seetõttu
  // tehakse kuni viis katset järjest pikeneva ooteajaga.
  const uint8_t kMaxAttempts = 5;
  for (uint8_t attempt = 1; attempt <= kMaxAttempts; attempt++) {
    uint32_t waitMs = 150 + (uint32_t)(attempt - 1) * 350;
    delay(waitMs);

    if (myIMU.begin(BNO08X_I2C_ADDR, Wire)) {
      myIMU.enableGameRotationVector(SEND_INTERVAL_MS);
      Serial.printf("[bno] BNO086 valmis, katse %d/%d\n", attempt, kMaxAttempts);
      delay(POST_BNO_READY_SETTLE_MS);
      return true;
    }

    Serial.printf("[bno] katse %d/%d ebaõnnestus\n", attempt, kMaxAttempts);
    if (attempt < kMaxAttempts) {
      Wire.end();
      delay(50);
      Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
      Wire.setClock(100000);
    }
  }
  return false;
}

// Tagastab true, kui andurilt saabus uus näit.
static bool bnoRead(float &qi, float &qj, float &qk, float &qr) {
  if (!myIMU.getSensorEvent()) return false;
  if (myIMU.getSensorEventID() != SENSOR_REPORTID_GAME_ROTATION_VECTOR) return false;

  qi = myIMU.getQuatI();
  qj = myIMU.getQuatJ();
  qk = myIMU.getQuatK();
  qr = myIMU.getQuatReal();
  return true;
}

// =======================================================================
//  Taasesitus: salvestatud liigutus failist (LittleFS)
// =======================================================================
//  Faili koostab tools/parquet_to_replayfile.py.
//  Päis 16 baiti: "BRPF", versioon, näitude arv, samm mikrosekundites.
//  Iga näit 16 baiti: qi, qj, qk, qr (float32).
//  Fail laaditakse käsuga "replay on" korraga mällu, et välkmälu lugemine
//  ei mõjutaks saatmise ajastust.

struct ReplaySample { float qi, qj, qk, qr; };

static ReplaySample *g_replayBuf        = nullptr;
static uint32_t      g_replayCount      = 0;
static uint32_t      g_replayIntervalUs = 0;
static uint32_t      g_replayStartUs    = 0;
static int32_t       g_replayLastIdx    = -1;

// Kumbki andur loeb oma faili SENSOR_ID järgi.
static bool replayFileLoad() {
  if (g_replayBuf != nullptr) return true;

  const char *path = (SENSOR_ID == 1) ? "/replay_sensor1.bin" : "/replay_sensor2.bin";

  if (!LittleFS.begin(false)) {
    Serial.println("[replay] LittleFS ei käivitunud (fail laadimata? pio run -t uploadfs)");
    return false;
  }
  File f = LittleFS.open(path, "r");
  if (!f) {
    Serial.printf("[replay] faili ei leitud: %s\n", path);
    return false;
  }

  uint8_t header[16];
  if (f.read(header, sizeof(header)) != sizeof(header) || memcmp(header, "BRPF", 4) != 0) {
    Serial.println("[replay] vale failipäis");
    f.close();
    return false;
  }
  uint32_t n, intervalUs;
  memcpy(&n, header + 8, 4);
  memcpy(&intervalUs, header + 12, 4);

  g_replayBuf = (ReplaySample *)malloc((size_t)n * sizeof(ReplaySample));
  if (g_replayBuf == nullptr) {
    Serial.println("[replay] mälu ei jätku");
    f.close();
    return false;
  }
  size_t expected = (size_t)n * sizeof(ReplaySample);
  size_t got = f.read((uint8_t *)g_replayBuf, expected);
  f.close();
  if (got != expected) {
    Serial.println("[replay] fail on lühem kui päises märgitud");
    free(g_replayBuf);
    g_replayBuf = nullptr;
    return false;
  }

  g_replayCount      = n;
  g_replayIntervalUs = intervalUs;
  Serial.printf("[replay] laaditud %u näitu failist %s, samm %u us\n", n, path, intervalUs);
  return true;
}

// Annab järgmise näidu taasesituse algusest möödunud aja järgi. Kui uue
// näidu aeg pole veel käes, tagastab false nagu bnoRead(). Faili lõpus
// alustatakse uuesti algusest.
static bool replayFromFile(float &qi, float &qj, float &qk, float &qr) {
  if (g_replayBuf == nullptr || g_replayCount == 0) return false;

  uint32_t elapsedUs = (uint32_t)esp_timer_get_time() - g_replayStartUs;
  uint32_t idx = (elapsedUs / g_replayIntervalUs) % g_replayCount;

  if ((int32_t)idx == g_replayLastIdx) return false;
  g_replayLastIdx = (int32_t)idx;

  qi = g_replayBuf[idx].qi;
  qj = g_replayBuf[idx].qj;
  qk = g_replayBuf[idx].qk;
  qr = g_replayBuf[idx].qr;
  return true;
}

// Uus orientatsiooni näit andurilt või taasesituse failist.
static bool getOrientation(float &qi, float &qj, float &qk, float &qr) {
  if (g_replayMode) return replayFromFile(qi, qj, qk, qr);
  return bnoRead(qi, qj, qk, qr);
}

// =======================================================================
//  Sidearhitektuurid: ESP-NOW, UDP, TCP, MQTT
// =======================================================================

static void wifiAndEspNowInit() {
  WiFi.mode(WIFI_STA);

  // Wi-Fi ühendus on vajalik UDP, TCP ja MQTT jaoks.
  if (strlen(WIFI_SSID) > 0) {
    Serial.printf("[wifi] ühendun võrku '%s'...\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t startMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startMs < 15000) {
      delay(200);
      blinkLedError();
    }
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[wifi] ühendatud, IP=%s, kanal=%d\n",
                    WiFi.localIP().toString().c_str(), WiFi.channel());
    } else {
      Serial.println("[wifi] ühendus ebaõnnestus, töötab ainult ESP-NOW");
    }
  } else {
    WiFi.disconnect();
  }
  // Wi-Fi energiasäästurežiim välja, et see ei lisaks viivitust.
  esp_wifi_set_ps(WIFI_PS_NONE);

  if (esp_now_init() != ESP_OK) {
    haltWithReason("esp_now_init() ebaõnnestus");
  }

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, RECEIVER_MAC, 6);
  peer.channel = 0;  // 0 = sama kanal, millel on Wi-Fi ühendus
  peer.encrypt = false;
  esp_now_add_peer(&peer);
}

static bool transportSendEspNow(const bomsh_packet_t &pkt) {
  return esp_now_send(RECEIVER_MAC, (const uint8_t *)&pkt, BOMSH_PACKET_SIZE) == ESP_OK;
}

// UDP: üks datagramm = üks pakett.
static bool transportSendUdp(const bomsh_packet_t &pkt) {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (!g_udp.beginPacket(BRIDGE_PC_IP, BRIDGE_UDP_PORT)) return false;
  size_t written = g_udp.write((const uint8_t *)&pkt, BOMSH_PACKET_SIZE);
  bool ok = g_udp.endPacket() == 1;
  return ok && written == BOMSH_PACKET_SIZE;
}

// TCP: püsiühendus sillaga; katkemisel uus ühendus kõige rohkem kord 0,5 s jooksul.
static bool transportSendTcp(const bomsh_packet_t &pkt) {
  if (WiFi.status() != WL_CONNECTED) return false;

  if (!g_tcpClient.connected()) {
    static uint32_t lastAttemptMs = 0;
    uint32_t nowMs = millis();
    if (nowMs - lastAttemptMs < 500) return false;
    lastAttemptMs = nowMs;

    if (!g_tcpClient.connect(BRIDGE_PC_IP, BRIDGE_TCP_PORT)) return false;
    g_tcpClient.setNoDelay(true);  // Nagle'i algoritm välja
    Serial.println("[tcp] ühendus sillaga loodud");
  }

  size_t written = g_tcpClient.write((const uint8_t *)&pkt, BOMSH_PACKET_SIZE);
  if (written != BOMSH_PACKET_SIZE) {
    Serial.println("[tcp] saatmine ebaõnnestus, ühendus suletakse");
    g_tcpClient.stop();
    return false;
  }
  return true;
}

// MQTT: andur avaldab paketid vahendusserverile, sild tellib need.
static bool mqttEnsureConnected() {
  if (WiFi.status() != WL_CONNECTED) return false;
  if (g_mqttClient.connected()) return true;

  static uint32_t lastAttemptMs = 0;
  uint32_t nowMs = millis();
  if (nowMs - lastAttemptMs < 1000) return false;
  lastAttemptMs = nowMs;

  g_mqttClient.begin(MQTT_HOST, MQTT_PORT, g_mqttNetClient);
  char clientId[32];
  snprintf(clientId, sizeof(clientId), "bomsh-sensor-%d", (int)SENSOR_ID);
  if (!g_mqttClient.connect(clientId)) {
    Serial.printf("[mqtt] ühendus ebaõnnestus (lastError=%d)\n", (int)g_mqttClient.lastError());
    return false;
  }
  g_mqttNetClient.setNoDelay(true);  // Nagle'i algoritm välja
  Serial.printf("[mqtt] ühendatud %s:%d\n", MQTT_HOST, MQTT_PORT);
  return true;
}

static bool transportSendMqtt(const bomsh_packet_t &pkt) {
  if (!mqttEnsureConnected()) return false;
  int qos = (g_activeChannel == BOMSH_CH_MQTT_Q1_LOCAL) ? 1 : 0;
  return g_mqttClient.publish(MQTT_TOPIC, (const char *)&pkt, BOMSH_PACKET_SIZE,
                              /*retained=*/false, qos);
}

// Saadab paketi esmalt koopiana USB kaudu (lipp BOMSH_FLAG_USB_MIRROR) ja
// kohe seejärel valitud sidearhitektuuri kaudu.
static void sendPacket(bomsh_packet_t pkt) {
  pkt.t_tx_us = (uint32_t)esp_timer_get_time();
  bomsh_packet_finalize(&pkt);

  if (g_activeChannel == BOMSH_CH_USB) {
    Serial.write((const uint8_t *)&pkt, BOMSH_PACKET_SIZE);
    return;
  }

  bomsh_packet_t mirror = pkt;
  mirror.flags |= BOMSH_FLAG_USB_MIRROR;
  bomsh_packet_finalize(&mirror);  // kontrollsumma uuesti, sest lipp muutus
  Serial.write((const uint8_t *)&mirror, BOMSH_PACKET_SIZE);

  switch (g_activeChannel) {
    case BOMSH_CH_ESPNOW:        transportSendEspNow(pkt); break;
    case BOMSH_CH_UDP:           transportSendUdp(pkt);    break;
    case BOMSH_CH_TCP:           transportSendTcp(pkt);    break;
    case BOMSH_CH_MQTT_Q0_LOCAL:
    case BOMSH_CH_MQTT_Q1_LOCAL: transportSendMqtt(pkt);   break;
    default: break;
  }
}

// =======================================================================
//  USB kaudu saabuvad käsud
// =======================================================================

static void handleCommand(const char *cmd) {
  if (strncmp(cmd, "ch ", 3) == 0) {
    int ch = atoi(cmd + 3);
    if (ch >= 0 && ch < BOMSH_CH_COUNT) {
      g_activeChannel = (bomsh_channel_t)ch;
    }
  } else if (strcmp(cmd, "replay on") == 0) {
    if (replayFileLoad()) {
      g_replayStartUs = (uint32_t)esp_timer_get_time();
      g_replayLastIdx = -1;
      g_replayMode = true;
    }
  } else if (strcmp(cmd, "replay off") == 0) {
    g_replayMode = false;
  }
}

static void pollSerialCommands() {
  static char buf[32];
  static uint8_t len = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) {
        buf[len] = 0;
        handleCommand(buf);
        len = 0;
      }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// =======================================================================
//  setup() / loop()
// =======================================================================

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1500);  // aeg USB-ühenduse loomiseks

  pinMode(PIN_LED_R, OUTPUT);
  pinMode(PIN_LED_G, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);

  // ADC seaded, mille jaoks aku teisendustegur on määratud.
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT_ADC, ADC_11db);

  Serial.println("[boot] andurimoodul käivitub");

  wifiAndEspNowInit();

  if (!bnoInit()) {
    haltWithReason("BNO086 ei käivitunud");
  }

  Serial.println("[boot] valmis, põhitsükkel algab");
}

void loop() {
  uint32_t nowMs = millis();

  pollSerialCommands();
  g_mqttClient.loop();  // MQTT ühenduse hooldus ja QoS 1 kinnitused

  static uint32_t lastSend = 0;
  if (nowMs - lastSend >= SEND_INTERVAL_MS) {
    lastSend = nowMs;

    float qi, qj, qk, qr;
    if (!getOrientation(qi, qj, qk, qr)) {
      return;  // uut näitu pole, paketti ei saadeta
    }

    bomsh_packet_t pkt = {};
    pkt.sensor_id   = SENSOR_ID;
    pkt.channel_id  = (uint8_t)g_activeChannel;
    pkt.packet_id   = g_packetId++;
    pkt.t_sample_us = (uint32_t)esp_timer_get_time();
    pkt.qi = qi;
    pkt.qj = qj;
    pkt.qk = qk;
    pkt.qr = qr;
    pkt.flags = g_replayMode ? BOMSH_FLAG_REPLAY : 0;
    pkt.battery_mv = readBatteryMv();
    pkt.seq_ch = (uint8_t)(g_packetId & 0xFF);

    sendPacket(pkt);
  }

  updateLed(nowMs);
}
