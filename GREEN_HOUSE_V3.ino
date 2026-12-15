#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <DHT.h>
#include <Preferences.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// =========================================================================
// 1. KREDENSIAL WI-FI & EMQX CLOUD (AKUN KHUSUS PERANGKAT ESP32)
// =========================================================================
const char* WIFI_SSID         = "Halo";
const char* WIFI_PASSWORD     = "123456789";

const char* MQTT_BROKER       = "iaa1a1da.ala.asia-southeast1.emqxsl.com";
const int   MQTT_PORT         = 8883;
// Sesuaikan dengan akun khusus perangkat di EMQX Cloud (case-sensitive) dengan ACL:
// - Publish:   smartgreenhouse/project01/data, smartgreenhouse/project01/status
// - Subscribe: smartgreenhouse/project01/cmd, smartgreenhouse/project01/config, smartgreenhouse/project01/hb
const char* MQTT_USER         = "ESP32_GREENHOUSE";
const char* MQTT_PASS         = "tanyayangbuat";
const char* MQTT_TOPIC        = "smartgreenhouse/project01/data";
const char* MQTT_TOPIC_STATUS = "smartgreenhouse/project01/status";
const char* MQTT_TOPIC_CMD    = "smartgreenhouse/project01/cmd";
const char* MQTT_TOPIC_CONFIG = "smartgreenhouse/project01/config";
const char* MQTT_TOPIC_HB     = "smartgreenhouse/project01/hb";

// Tempel Root CA PEM dari dashboard EMQX Cloud (Deployment Overview -> CA Certificate)
const char* MQTT_CA_CERT = R"EOF(
2031.11.10
)EOF";

// =========================================================================
// 2. PARAMETER AMBANG BATAS DEFAULT & HISTERESIS MINIMAL
// =========================================================================
const float DEFAULT_SUHU_KIPAS_ON  = 29.0; // Kipas ON jika suhu > batas ON
const float DEFAULT_SUHU_KIPAS_OFF = 28.0; // Kipas OFF jika suhu < batas OFF

const float DEFAULT_LEMBAB_FOG_ON  = 65.0; // Fogger ON jika kelembaban < batas ON
const float DEFAULT_LEMBAB_FOG_OFF = 70.0; // Fogger OFF jika kelembaban > batas OFF

const float DEFAULT_SUHU_ALARM_ON  = 30.0; // Buzzer malam ON jika suhu > batas ON
const float DEFAULT_SUHU_ALARM_OFF = 25.0; // Buzzer malam OFF jika suhu < batas OFF

// Zona mati (hysteresis) minimal agar relay tidak cepat bergetar
const float HISTERESIS_MIN_SUHU   = 0.5; // Minimal ON - OFF suhu = 0.5 °C
const float HISTERESIS_MIN_LEMBAB = 1.0; // Minimal OFF - ON kelembaban = 1.0 %

float suhuKipasOn  = DEFAULT_SUHU_KIPAS_ON;
float suhuKipasOff = DEFAULT_SUHU_KIPAS_OFF;
float lembabFogOn  = DEFAULT_LEMBAB_FOG_ON;
float lembabFogOff = DEFAULT_LEMBAB_FOG_OFF;
float suhuAlarmOn  = DEFAULT_SUHU_ALARM_ON;
float suhuAlarmOff = DEFAULT_SUHU_ALARM_OFF;

uint32_t cfgSeq    = 0;
bool     cfgOk     = true;
char     cfgBagian[12] = "all";

// Toleransi gagal baca sensor berturut-turut sebelum beralih ke mode MANUAL (~6 detik)
const int MAKS_ERROR_BERTURUT = 3;

// Batas waktu tanpa heartbeat dari web sebelum otomatis kembali ke KONTROL OTOMATIS (7 detik)
const unsigned long TIMEOUT_HEARTBEAT_WEB = 7000;

// =========================================================================
// 3. KONFIGURASI PIN ESP32 & LOGIKA MODUL
// =========================================================================
#define PIN_DHT     4     // Pin Data Sensor DHT22 (GPIO 4 aman saat booting)
#define PIN_LDR     13    // Pin Digital Output (DO) Modul LDR
#define PIN_RELAY1  27    // Relay Channel 1 -> 2 Kipas DC (Terminal COM & NO)
#define PIN_RELAY2  26    // Relay Channel 2 -> Fogger Ultrasonic (Terminal COM & NO)
#define PIN_BUZZER  19    // Buzzer Aktif Alarm Malam
// Pin I2C LCD menggunakan GPIO 21 (SDA) dan GPIO 22 (SCL)

#define TIPE_DHT    DHT22

LiquidCrystal_I2C lcd(0x27, 16, 2);
bool lcdSiap = false;

// Modul Relay 2-Channel Songle (Active-LOW) pada terminal COM & NO:
#define RELAY_ON    LOW
#define RELAY_OFF   HIGH

// Logika Modul LDR: HIGH = Malam (Gelap), LOW = Siang (Terang)
#define KONDISI_MALAM HIGH

// =========================================================================
// 4. TIMER, ANTREAN PERINTAH, KONFIGURASI & VARIABEL SISTEM
// =========================================================================
const unsigned long INTERVAL_DHT            = 2000;  // Baca DHT22 tiap 2 detik
const unsigned long DEBOUNCE_LDR            = 3000;  // Cahaya stabil 3 detik untuk ganti mode
const unsigned long INTERVAL_BUZZER         = 500;   // Kecepatan kedip alarm (0.5 detik)
const unsigned long INTERVAL_LCD            = 500;   // Refresh LCD & Serial (0.5 detik)
const unsigned long INTERVAL_WIFI_RECONNECT = 15000; // Jeda reconnect Wi-Fi (15 detik)
const unsigned long INTERVAL_MQTT_RECONNECT = 5000;  // Jeda reconnect MQTT (5 detik)

DHT dht(PIN_DHT, TIPE_DHT);
Preferences prefs;
WiFiClientSecure espClient;
PubSubClient mqttClient(espClient);

// Mutex spinlock untuk data lintas core & mutex Serial agar log tidak bertabrakan
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
SemaphoreHandle_t serialMutex = nullptr;

float suhu            = 0.0;
float lembab          = 0.0;
bool  pernahBacaValid = false;
bool  sensorError     = false;
int   errorBerturutan = 0;

bool isMalam = false;
bool statusLDRTerakhir = false;
unsigned long waktuPerubahanLDR = 0;

// Mode kontrol: false = OTOMATIS, true = MANUAL
bool modeManual = false;
unsigned long waktuHeartbeatWebTerakhir = 0;
volatile bool adaHeartbeatWeb = false;

// Status hasil perhitungan mode OTOMATIS
bool autoKipas  = false;
bool autoFogger = false;
bool autoBuzzer = false;

// Status pilihan operator pada mode MANUAL
bool manualKipas  = false;
bool manualFogger = false;
bool manualBuzzer = false;

// Status akhir aktuator yang dieksekusi ke hardware
bool statusKipas  = false;
bool statusFogger = false;
bool statusBuzzer = false;

// Antrean FIFO perintah masuk dari Core 0 (MQTT Subscribe) menuju Core 1
struct PerintahMQTT {
  char jenis[10];  // "mode" atau "aktuator"
  char target[12]; // "kipas", "fogger", "buzzer"
  char aksi[8];    // "MANUAL", "AUTO", "ON", "OFF"
};

const size_t UKURAN_ANTREAN_CMD = 12;
PerintahMQTT antreanCmd[UKURAN_ANTREAN_CMD];
size_t cmdHead  = 0;
size_t cmdTail  = 0;
size_t cmdCount = 0;

// Buffer revisi batas per bagian dari Core 0 menuju Core 1
struct KonfigMasuk {
  char  bagian[12]; // "kipas", "fog", "buzzer"
  float valOn;
  float valOff;
};

bool adaKonfigBaru    = false;
bool konfigMasukValid = false;
KonfigMasuk konfigMasuk = { "kipas", DEFAULT_SUHU_KIPAS_ON, DEFAULT_SUHU_KIPAS_OFF };

// Variabel snapshot untuk dikirim oleh Core 0 ke EMQX Cloud
volatile bool mqttTerhubung   = false;
volatile bool adaDataBaruMQTT = false;
bool     snapError            = false;
bool     snapManual           = false;
bool     snapMalam            = false;
float    snapSuhu             = 0.0;
float    snapLembab           = 0.0;
bool     snapKipas            = false;
bool     snapFogger           = false;
bool     snapBuzzer           = false;
uint32_t snapCfgSeq           = 0;
bool     snapCfgOk            = true;
char     snapCfgBagian[12]    = "all";
float    snapKOn              = DEFAULT_SUHU_KIPAS_ON;
float    snapKOff             = DEFAULT_SUHU_KIPAS_OFF;
float    snapFOn              = DEFAULT_LEMBAB_FOG_ON;
float    snapFOff             = DEFAULT_LEMBAB_FOG_OFF;
float    snapAOn              = DEFAULT_SUHU_ALARM_ON;
float    snapAOff             = DEFAULT_SUHU_ALARM_OFF;

unsigned long waktuBacaDHTSebelumnya = 0;
unsigned long waktuBuzzerSebelumnya  = 0;
unsigned long waktuLCDSebelumnya     = 0;
bool kondisiBeep = false;

void logSerial(const char* format, ...) {
  char buffer[240];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);

  if (serialMutex != nullptr) {
    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      Serial.println(buffer);
      xSemaphoreGive(serialMutex);
    }
  } else {
    Serial.println(buffer);
  }
}

bool validasiBatasSuhu(float sOn, float sOff) {
  if (!isfinite(sOn) || !isfinite(sOff)) return false;
  if (fabsf(sOn) > 1000.0f || fabsf(sOff) > 1000.0f) return false;
  const long on10  = lroundf(sOn * 10.0f);
  const long off10 = lroundf(sOff * 10.0f);
  const long min10 = lroundf(HISTERESIS_MIN_SUHU * 10.0f);
  if (on10 < -400 || on10 > 800 || off10 < -400 || off10 > 800) return false;
  return ((on10 - off10) >= min10);
}

bool validasiBatasLembab(float fOn, float fOff) {
  if (!isfinite(fOn) || !isfinite(fOff)) return false;
  if (fabsf(fOn) > 1000.0f || fabsf(fOff) > 1000.0f) return false;
  const long on10  = lroundf(fOn * 10.0f);
  const long off10 = lroundf(fOff * 10.0f);
  const long min10 = lroundf(HISTERESIS_MIN_LEMBAB * 10.0f);
  if (on10 < 0 || on10 > 1000 || off10 < 0 || off10 > 1000) return false;
  return ((off10 - on10) >= min10);
}

float bulatkanSatuDesimal(float nilai) {
  return roundf(nilai * 10.0f) / 10.0f;
}

void muatBatasDariNVS() {
  if (!prefs.begin("greenhouse", true)) {
    logSerial("[NVS] Gagal membuka partisi NVS, memakai batas default.");
    return;
  }

  float kOn  = prefs.getFloat("kOn", DEFAULT_SUHU_KIPAS_ON);
  float kOff = prefs.getFloat("kOff", DEFAULT_SUHU_KIPAS_OFF);
  float fOn  = prefs.getFloat("fOn", DEFAULT_LEMBAB_FOG_ON);
  float fOff = prefs.getFloat("fOff", DEFAULT_LEMBAB_FOG_OFF);
  float aOn  = prefs.getFloat("aOn", DEFAULT_SUHU_ALARM_ON);
  float aOff = prefs.getFloat("aOff", DEFAULT_SUHU_ALARM_OFF);
  prefs.end();

  if (validasiBatasSuhu(kOn, kOff)) {
    suhuKipasOn  = bulatkanSatuDesimal(kOn);
    suhuKipasOff = bulatkanSatuDesimal(kOff);
  }
  if (validasiBatasLembab(fOn, fOff)) {
    lembabFogOn  = bulatkanSatuDesimal(fOn);
    lembabFogOff = bulatkanSatuDesimal(fOff);
  }
  if (validasiBatasSuhu(aOn, aOff)) {
    suhuAlarmOn  = bulatkanSatuDesimal(aOn);
    suhuAlarmOff = bulatkanSatuDesimal(aOff);
  }

  logSerial(
    "[NVS] Batas aktif | Kipas: >%.1f/<%.1f C | Fog: <%.1f/>%.1f %% | Buzzer: >%.1f/<%.1f C",
    suhuKipasOn, suhuKipasOff, lembabFogOn, lembabFogOff, suhuAlarmOn, suhuAlarmOff
  );
}

void simpanBatasKeNVS() {
  if (!prefs.begin("greenhouse", false)) {
    logSerial("[NVS] Gagal membuka partisi NVS untuk menulis.");
    return;
  }

  prefs.putFloat("kOn", suhuKipasOn);
  prefs.putFloat("kOff", suhuKipasOff);
  prefs.putFloat("fOn", lembabFogOn);
  prefs.putFloat("fOff", lembabFogOff);
  prefs.putFloat("aOn", suhuAlarmOn);
  prefs.putFloat("aOff", suhuAlarmOff);
  prefs.end();
}

void resetSemuaOutputManualOff() {
  manualKipas  = false;
  manualFogger = false;
  manualBuzzer = false;
}

void masukModeManual(unsigned long waktuSekarang, const char* alasan) {
  modeManual = true;
  resetSemuaOutputManualOff();
  waktuHeartbeatWebTerakhir = waktuSekarang;
  logSerial("[CTRL] Beralih ke KONTROL MANUAL (%s) -> Semua output di-reset OFF", alasan);
}

void kembaliKeModeOtomatis(const char* alasan) {
  modeManual = false;
  resetSemuaOutputManualOff();
  if (pernahBacaValid && !sensorError) {
    evaluasiLogikaOtomatis();
  } else {
    autoKipas  = false;
    autoFogger = false;
    autoBuzzer = false;
  }
  logSerial("[CTRL] Kembali ke KONTROL OTOMATIS (%s)", alasan);
}

bool cekPerangkatI2C(byte alamat) {
  Wire.beginTransmission(alamat);
  return (Wire.endTransmission() == 0);
}

void cetakBarisLCD(uint8_t baris, const char* teks) {
  if (!lcdSiap) return;
  char buf[17];
  size_t i = 0;
  while (i < 16 && teks[i] != '\0') {
    buf[i] = teks[i];
    i++;
  }
  while (i < 16) {
    buf[i] = ' ';
    i++;
  }
  buf[16] = '\0';
  lcd.setCursor(0, baris);
  lcd.print(buf);
}

// Parser ketat untuk pasangan "key": "value" pada JSON datar
bool ekstrakStringJSON(const char* json, const char* key, char* out, size_t outSize) {
  if (json == nullptr || key == nullptr || out == nullptr || outSize < 2) {
    return false;
  }

  char polaKey[32];
  int panjangPola = snprintf(polaKey, sizeof(polaKey), "\"%s\"", key);
  if (panjangPola <= 0 || (size_t)panjangPola >= sizeof(polaKey)) {
    return false;
  }

  const char* p = json;
  while ((p = strstr(p, polaKey)) != nullptr) {
    if (p != json) {
      char sebelum = *(p - 1);
      if (sebelum != '{' && sebelum != ',' && !isspace((unsigned char)sebelum)) {
        p += panjangPola;
        continue;
      }
    }

    const char* q = p + panjangPola;
    while (*q != '\0' && isspace((unsigned char)*q)) q++;
    if (*q != ':') {
      p += panjangPola;
      continue;
    }
    q++;
    while (*q != '\0' && isspace((unsigned char)*q)) q++;
    if (*q != '"') {
      return false;
    }
    q++;

    size_t idx = 0;
    while (*q != '\0' && *q != '"') {
      if (*q == '\\' || idx >= outSize - 1) {
        return false;
      }
      out[idx++] = *q++;
    }
    if (*q != '"') {
      return false;
    }
    out[idx] = '\0';
    return true;
  }

  return false;
}

// Parser ketat untuk pasangan "key": 12.3 pada JSON datar
bool ekstrakFloatJSON(const char* json, const char* key, float* out) {
  if (json == nullptr || key == nullptr || out == nullptr) {
    return false;
  }

  char polaKey[32];
  int panjangPola = snprintf(polaKey, sizeof(polaKey), "\"%s\"", key);
  if (panjangPola <= 0 || (size_t)panjangPola >= sizeof(polaKey)) {
    return false;
  }

  const char* p = json;
  while ((p = strstr(p, polaKey)) != nullptr) {
    if (p != json) {
      char sebelum = *(p - 1);
      if (sebelum != '{' && sebelum != ',' && !isspace((unsigned char)sebelum)) {
        p += panjangPola;
        continue;
      }
    }

    const char* q = p + panjangPola;
    while (*q != '\0' && isspace((unsigned char)*q)) q++;
    if (*q != ':') {
      p += panjangPola;
      continue;
    }
    q++;
    while (*q != '\0' && isspace((unsigned char)*q)) q++;

    char* endPtr = nullptr;
    float hasil = strtof(q, &endPtr);
    if (endPtr == q || !isfinite(hasil)) {
      return false;
    }
    while (*endPtr != '\0' && isspace((unsigned char)*endPtr)) endPtr++;
    if (*endPtr != ',' && *endPtr != '}' && *endPtr != '\0') {
      return false;
    }

    *out = hasil;
    return true;
  }

  return false;
}

void dorongPerintahAntrean(const char* jenis, const char* target, const char* aksi) {
  portENTER_CRITICAL(&mux);
  if (cmdCount < UKURAN_ANTREAN_CMD) {
    strncpy(antreanCmd[cmdHead].jenis, jenis, sizeof(antreanCmd[cmdHead].jenis) - 1);
    antreanCmd[cmdHead].jenis[sizeof(antreanCmd[cmdHead].jenis) - 1] = '\0';
    strncpy(antreanCmd[cmdHead].target, target, sizeof(antreanCmd[cmdHead].target) - 1);
    antreanCmd[cmdHead].target[sizeof(antreanCmd[cmdHead].target) - 1] = '\0';
    strncpy(antreanCmd[cmdHead].aksi, aksi, sizeof(antreanCmd[cmdHead].aksi) - 1);
    antreanCmd[cmdHead].aksi[sizeof(antreanCmd[cmdHead].aksi) - 1] = '\0';
    cmdHead = (cmdHead + 1) % UKURAN_ANTREAN_CMD;
    cmdCount++;
  }
  portEXIT_CRITICAL(&mux);
}

bool ambilPerintahBerikutnya(PerintahMQTT* out) {
  bool ada = false;
  portENTER_CRITICAL(&mux);
  if (cmdCount > 0) {
    *out = antreanCmd[cmdTail];
    cmdTail = (cmdTail + 1) % UKURAN_ANTREAN_CMD;
    cmdCount--;
    ada = true;
  }
  portEXIT_CRITICAL(&mux);
  return ada;
}

void evaluasiLogikaOtomatis() {
  if (isMalam) {
    // --- MODE MALAM ---
    autoKipas  = false;
    autoFogger = false;

    if (suhu > suhuAlarmOn) {
      autoBuzzer = true;
    } else if (suhu < suhuAlarmOff) {
      autoBuzzer = false;
    }
  } else {
    // --- MODE SIANG (PRIORITAS KIPAS) ---
    autoBuzzer = false;

    if (suhu > suhuKipasOn) {
      autoKipas = true;
    } else if (suhu < suhuKipasOff) {
      autoKipas = false;
    }

    if (autoKipas) {
      autoFogger = false;
    } else {
      if (lembab < lembabFogOn) {
        autoFogger = true;
      } else if (lembab > lembabFogOff) {
        autoFogger = false;
      }
    }
  }
}

// =========================================================================
// CALLBACK MQTT UNTUK PERINTAH MODE, AKTUATOR, BATAS & HEARTBEAT (CORE 0)
// =========================================================================
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  char pesan[192];
  unsigned int len = (length < sizeof(pesan) - 1) ? length : (sizeof(pesan) - 1);
  memcpy(pesan, payload, len);
  pesan[len] = '\0';

  if (strcmp(topic, MQTT_TOPIC_HB) == 0) {
    portENTER_CRITICAL(&mux);
    adaHeartbeatWeb = true;
    portEXIT_CRITICAL(&mux);
    return;
  }

  if (strcmp(topic, MQTT_TOPIC_CMD) == 0) {
    char modeBaru[12];
    if (ekstrakStringJSON(pesan, "mode", modeBaru, sizeof(modeBaru))) {
      if (strcmp(modeBaru, "MANUAL") == 0 || strcmp(modeBaru, "AUTO") == 0) {
        portENTER_CRITICAL(&mux);
        adaHeartbeatWeb = true;
        portEXIT_CRITICAL(&mux);
        dorongPerintahAntrean("mode", "", modeBaru);
      }
      return;
    }

    char target[12];
    char aksi[8];
    if (!ekstrakStringJSON(pesan, "target", target, sizeof(target))) return;
    if (!ekstrakStringJSON(pesan, "aksi", aksi, sizeof(aksi))) return;

    bool targetValid = (strcmp(target, "kipas") == 0) ||
                       (strcmp(target, "fogger") == 0) ||
                       (strcmp(target, "buzzer") == 0);
    bool aksiValid   = (strcmp(aksi, "ON") == 0) || (strcmp(aksi, "OFF") == 0);
    if (!targetValid || !aksiValid) return;

    portENTER_CRITICAL(&mux);
    adaHeartbeatWeb = true;
    portEXIT_CRITICAL(&mux);
    dorongPerintahAntrean("aktuator", target, aksi);
    return;
  }

  if (strcmp(topic, MQTT_TOPIC_CONFIG) == 0) {
    char bagian[12];
    float vOn = 0.0f;
    float vOff = 0.0f;
    bool parseOk = false;

    if (ekstrakStringJSON(pesan, "bagian", bagian, sizeof(bagian))) {
      if (strcmp(bagian, "kipas") == 0) {
        parseOk = ekstrakFloatJSON(pesan, "kOn", &vOn) && ekstrakFloatJSON(pesan, "kOff", &vOff);
      } else if (strcmp(bagian, "fog") == 0) {
        parseOk = ekstrakFloatJSON(pesan, "fOn", &vOn) && ekstrakFloatJSON(pesan, "fOff", &vOff);
      } else if (strcmp(bagian, "buzzer") == 0) {
        parseOk = ekstrakFloatJSON(pesan, "aOn", &vOn) && ekstrakFloatJSON(pesan, "aOff", &vOff);
      }
    } else {
      strcpy(bagian, "all");
    }

    portENTER_CRITICAL(&mux);
    adaHeartbeatWeb  = true;
    konfigMasukValid = parseOk;
    strncpy(konfigMasuk.bagian, bagian, sizeof(konfigMasuk.bagian) - 1);
    konfigMasuk.bagian[sizeof(konfigMasuk.bagian) - 1] = '\0';
    if (parseOk) {
      konfigMasuk.valOn  = vOn;
      konfigMasuk.valOff = vOff;
    }
    adaKonfigBaru = true;
    portEXIT_CRITICAL(&mux);
  }
}

// =========================================================================
// TASK JARINGAN DI CORE 0 (NON-BLOCKING TERHADAP KONTROL & BUZZER)
// =========================================================================
void taskJaringan(void* pvParameters) {
  unsigned long waktuWifiSebelumnya = 0;
  unsigned long waktuMqttSebelumnya = 0;

  for (;;) {
    unsigned long sekarang = millis();

    // 1. Cek & kelola koneksi Wi-Fi
    if (WiFi.status() != WL_CONNECTED) {
      mqttTerhubung = false;
      if (sekarang - waktuWifiSebelumnya >= INTERVAL_WIFI_RECONNECT) {
        waktuWifiSebelumnya = sekarang;
        logSerial("[WIFI] Menghubungkan ulang ke %s...", WIFI_SSID);
        WiFi.reconnect();
      }
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    // 2. Cek & kelola koneksi EMQX Cloud (TLS Port 8883)
    if (!mqttClient.connected()) {
      mqttTerhubung = false;
      if (sekarang - waktuMqttSebelumnya >= INTERVAL_MQTT_RECONNECT) {
        waktuMqttSebelumnya = sekarang;
        String clientId = "ESP32-GH-" + String((uint32_t)ESP.getEfuseMac(), HEX);

        bool terhubung = mqttClient.connect(
          clientId.c_str(),
          MQTT_USER,
          MQTT_PASS,
          MQTT_TOPIC_STATUS,
          1,
          true,
          "offline"
        );

        if (terhubung) {
          mqttTerhubung = true;
          logSerial("[MQTT] Terhubung ke EMQX Cloud!");
          mqttClient.publish(MQTT_TOPIC_STATUS, "online", true);
          mqttClient.subscribe(MQTT_TOPIC_CMD);
          mqttClient.subscribe(MQTT_TOPIC_CONFIG);
          mqttClient.subscribe(MQTT_TOPIC_HB);
        } else {
          logSerial("[MQTT] Gagal terhubung, rc=%d", mqttClient.state());
        }
      }
    } else {
      mqttTerhubung = true;
      mqttClient.loop();

      // 3. Publish data JSON terbaru beserta mode kontrol & batas aktif
      bool kirimSekarang = false;
      bool locError, locManual, locMalam, locKipas, locFogger, locBuzzer, locCfgOk;
      uint32_t locCfgSeq;
      char locCfgBagian[12];
      float locSuhu, locLembab, locKOn, locKOff, locFOn, locFOff, locAOn, locAOff;

      portENTER_CRITICAL(&mux);
      if (adaDataBaruMQTT) {
        kirimSekarang   = true;
        adaDataBaruMQTT = false;
        locError        = snapError;
        locManual       = snapManual;
        locMalam        = snapMalam;
        locSuhu         = snapSuhu;
        locLembab       = snapLembab;
        locKipas        = snapKipas;
        locFogger       = snapFogger;
        locBuzzer       = snapBuzzer;
        locCfgSeq       = snapCfgSeq;
        locCfgOk        = snapCfgOk;
        strcpy(locCfgBagian, snapCfgBagian);
        locKOn          = snapKOn;
        locKOff         = snapKOff;
        locFOn          = snapFOn;
        locFOff         = snapFOff;
        locAOn          = snapAOn;
        locAOff         = snapAOff;
      }
      portEXIT_CRITICAL(&mux);

      if (kirimSekarang) {
        char payloadJSON[420];
        const char* teksCtrl = locManual ? "MANUAL" : "OTOMATIS";
        // HOLD hanya berlaku saat mode OTOMATIS, tidak error, mode SIANG, dan kipas ON
        const char* teksFog  = locFogger
          ? "ON"
          : ((!locManual && !locError && !locMalam && locKipas) ? "HLD" : "OFF");

        snprintf(
          payloadJSON,
          sizeof(payloadJSON),
          "{\"error\":%s,\"ctrl\":\"%s\",\"mode\":\"%s\",\"suhu\":%.1f,\"lembab\":%.1f,\"kipas\":\"%s\",\"fogger\":\"%s\",\"alarm\":\"%s\",\"cfgSeq\":%lu,\"cfgOk\":%s,\"cfgBagian\":\"%s\",\"cfg\":{\"kOn\":%.1f,\"kOff\":%.1f,\"fOn\":%.1f,\"fOff\":%.1f,\"aOn\":%.1f,\"aOff\":%.1f}}",
          locError ? "true" : "false",
          teksCtrl,
          locMalam ? "MALAM" : "SIANG",
          locSuhu,
          locLembab,
          locKipas ? "ON" : "OFF",
          teksFog,
          locBuzzer ? "ON" : "OFF",
          (unsigned long)locCfgSeq,
          locCfgOk ? "true" : "false",
          locCfgBagian,
          locKOn, locKOff, locFOn, locFOff, locAOn, locAOff
        );

        mqttClient.publish(MQTT_TOPIC, payloadJSON, true);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void setup() {
  // Set status OFF sebelum pinMode OUTPUT agar relay tidak berkedip saat boot
  digitalWrite(PIN_RELAY1, RELAY_OFF);
  digitalWrite(PIN_RELAY2, RELAY_OFF);
  digitalWrite(PIN_BUZZER, LOW);

  pinMode(PIN_RELAY1, OUTPUT);
  pinMode(PIN_RELAY2, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LDR, INPUT);

  serialMutex = xSemaphoreCreateMutex();
  Serial.begin(115200);
  muatBatasDariNVS();
  dht.begin();

  isMalam = (digitalRead(PIN_LDR) == KONDISI_MALAM);
  statusLDRTerakhir = isMalam;

  // Inisialisasi LCD 16x2 I2C
  Wire.begin(21, 22);
  if (cekPerangkatI2C(0x27)) {
    lcd = LiquidCrystal_I2C(0x27, 16, 2);
    lcdSiap = true;
  } else if (cekPerangkatI2C(0x3F)) {
    lcd = LiquidCrystal_I2C(0x3F, 16, 2);
    lcdSiap = true;
  }

  if (lcdSiap) {
    lcd.init();
    lcd.backlight();
    cetakBarisLCD(0, "SMART GREENHOUSE");
    cetakBarisLCD(1, "Konek EMQX TLS..");
  }

  // Konfigurasi Wi-Fi & TLS EMQX Cloud (Port 8883)
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  if (strstr(MQTT_CA_CERT, "BEGIN CERTIFICATE") != nullptr) {
    espClient.setCACert(MQTT_CA_CERT);
    logSerial("[TLS] Verifikasi sertifikat CA EMQX aktif.");
  } else {
    espClient.setInsecure();
    logSerial("[TLS] PERINGATAN: MQTT_CA_CERT belum diisi, memakai mode tanpa verifikasi.");
  }
  espClient.setTimeout(5);

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(640);
  mqttClient.setKeepAlive(15);

  // Jalankan task Wi-Fi & MQTT di Core 0 (Stack 10KB untuk TLS)
  xTaskCreatePinnedToCore(
    taskJaringan,
    "TaskMQTT",
    10240,
    nullptr,
    1,
    nullptr,
    0
  );

  delay(1500);
  if (lcdSiap) lcd.clear();

  logSerial("=== SISTEM SMART GREENHOUSE (DHT22 + AUTO/MANUAL + NVS) SIAP ===");
  waktuBacaDHTSebelumnya = millis() - INTERVAL_DHT;
}

void loop() {
  unsigned long waktuSekarang = millis();
  bool perluPublishSegera = false;

  // =======================================================================
  // 1. PERBARUI HEARTBEAT WEB & CEK PEMUTUSAN WI-FI / PENUTUPAN WEB
  // =======================================================================
  bool terimaHeartbeat = false;
  portENTER_CRITICAL(&mux);
  if (adaHeartbeatWeb) {
    terimaHeartbeat = true;
    adaHeartbeatWeb = false;
  }
  portEXIT_CRITICAL(&mux);

  if (terimaHeartbeat) {
    waktuHeartbeatWebTerakhir = waktuSekarang;
  }

  // =======================================================================
  // 2. CEK REVISI BATAS SUHU & KELEMBABAN PER BAGIAN DARI WEB (SIMPAN NVS)
  // =======================================================================
  bool terimaKonfig = false;
  bool locParseOk   = false;
  KonfigMasuk locKonfig;

  portENTER_CRITICAL(&mux);
  if (adaKonfigBaru) {
    terimaKonfig  = true;
    locParseOk    = konfigMasukValid;
    adaKonfigBaru = false;
    locKonfig     = konfigMasuk;
  }
  portEXIT_CRITICAL(&mux);

  if (terimaKonfig) {
    cfgSeq++;
    strncpy(cfgBagian, locKonfig.bagian, sizeof(cfgBagian) - 1);
    cfgBagian[sizeof(cfgBagian) - 1] = '\0';

    if (locParseOk) {
      float vOn  = bulatkanSatuDesimal(locKonfig.valOn);
      float vOff = bulatkanSatuDesimal(locKonfig.valOff);

      if (strcmp(cfgBagian, "kipas") == 0 && validasiBatasSuhu(vOn, vOff)) {
        suhuKipasOn  = vOn;
        suhuKipasOff = vOff;
        cfgOk        = true;
        simpanBatasKeNVS();
        logSerial("[CFG #%lu OK] Batas KIPAS -> ON > %.1f C | OFF < %.1f C",
                  (unsigned long)cfgSeq, suhuKipasOn, suhuKipasOff);
      } else if (strcmp(cfgBagian, "fog") == 0 && validasiBatasLembab(vOn, vOff)) {
        lembabFogOn  = vOn;
        lembabFogOff = vOff;
        cfgOk        = true;
        simpanBatasKeNVS();
        logSerial("[CFG #%lu OK] Batas FOG -> ON < %.1f %% | OFF > %.1f %%",
                  (unsigned long)cfgSeq, lembabFogOn, lembabFogOff);
      } else if (strcmp(cfgBagian, "buzzer") == 0 && validasiBatasSuhu(vOn, vOff)) {
        suhuAlarmOn  = vOn;
        suhuAlarmOff = vOff;
        cfgOk        = true;
        simpanBatasKeNVS();
        logSerial("[CFG #%lu OK] Batas BUZZER -> ON > %.1f C | OFF < %.1f C",
                  (unsigned long)cfgSeq, suhuAlarmOn, suhuAlarmOff);
      } else {
        cfgOk = false;
        logSerial("[CFG #%lu DITOLAK] Nilai %s melanggar rentang atau histeresis minimal.",
                  (unsigned long)cfgSeq, cfgBagian);
      }

      if (cfgOk && !modeManual && pernahBacaValid && !sensorError) {
        evaluasiLogikaOtomatis();
      }
    } else {
      cfgOk = false;
      logSerial("[CFG #%lu DITOLAK] Format JSON konfigurasi tidak valid.", (unsigned long)cfgSeq);
    }

    perluPublishSegera = true;
  }

  // =======================================================================
  // 3. PROSES PERINTAH PERPINDAHAN MODE & TOMBOL MANUAL DARI WEB
  // =======================================================================
  PerintahMQTT cmd;
  while (ambilPerintahBerikutnya(&cmd)) {
    if (strcmp(cmd.jenis, "mode") == 0) {
      if (strcmp(cmd.aksi, "MANUAL") == 0) {
        masukModeManual(waktuSekarang, "Permintaan operator web");
        perluPublishSegera = true;
      } else if (strcmp(cmd.aksi, "AUTO") == 0) {
        if (sensorError) {
          logSerial("[CTRL] Permintaan KONTROL OTOMATIS ditolak karena sensor DHT22 sedang gagal.");
          perluPublishSegera = true;
        } else {
          kembaliKeModeOtomatis("Permintaan operator web");
          perluPublishSegera = true;
        }
      }
    } else if (strcmp(cmd.jenis, "aktuator") == 0) {
      if (!modeManual) {
        logSerial("[CMD] Perintah manual diabaikan karena sedang dalam KONTROL OTOMATIS.");
        continue;
      }

      bool nilaiBaru = (strcmp(cmd.aksi, "ON") == 0);
      if (strcmp(cmd.target, "kipas") == 0) {
        manualKipas        = nilaiBaru;
        perluPublishSegera = true;
        logSerial("[MANUAL] KIPAS -> %s", nilaiBaru ? "ON" : "OFF");
      } else if (strcmp(cmd.target, "fogger") == 0) {
        manualFogger       = nilaiBaru;
        perluPublishSegera = true;
        logSerial("[MANUAL] FOGGER -> %s", nilaiBaru ? "ON" : "OFF");
      } else if (strcmp(cmd.target, "buzzer") == 0) {
        manualBuzzer       = nilaiBaru;
        perluPublishSegera = true;
        logSerial("[MANUAL] BUZZER -> %s", nilaiBaru ? "ON" : "OFF");
      }
    }
  }

  // =======================================================================
  // 4. BACA SENSOR LDR DENGAN DEBOUNCE 3 DETIK
  // =======================================================================
  int bacaLDRMentah = digitalRead(PIN_LDR);
  bool bacaMalamSekarang = (bacaLDRMentah == KONDISI_MALAM);

  if (bacaMalamSekarang != statusLDRTerakhir) {
    waktuPerubahanLDR = waktuSekarang;
    statusLDRTerakhir = bacaMalamSekarang;
  }
  if (waktuSekarang - waktuPerubahanLDR >= DEBOUNCE_LDR) {
    if (isMalam != statusLDRTerakhir) {
      isMalam = statusLDRTerakhir;
      logSerial("[MODE] Beralih ke mode cahaya: %s", isMalam ? "MALAM" : "SIANG");
      if (!modeManual && pernahBacaValid && !sensorError) {
        evaluasiLogikaOtomatis();
      }
      perluPublishSegera = true;
    }
  }

  // =======================================================================
  // 5. BACA DHT22 & EVALUASI LOGIKA OTOMATIS (TIAP 2 DETIK)
  // =======================================================================
  if (waktuSekarang - waktuBacaDHTSebelumnya >= INTERVAL_DHT) {
    waktuBacaDHTSebelumnya = waktuSekarang;

    float bacaSuhu   = dht.readTemperature();
    float bacaLembab = dht.readHumidity();

    bool bacaTidakValid = isnan(bacaSuhu) || isnan(bacaLembab) ||
                          (bacaSuhu < -40.0 || bacaSuhu > 80.0) ||
                          (bacaLembab < 0.0 || bacaLembab > 100.0);

    if (bacaTidakValid) {
      errorBerturutan++;
      logSerial("[WARN] Gagal membaca sensor DHT22 di GPIO %d (%dx berturut-turut)",
                PIN_DHT, errorBerturutan);

      if (errorBerturutan >= MAKS_ERROR_BERTURUT) {
        bool baruError = !sensorError;
        sensorError    = true;
        autoKipas      = false;
        autoFogger     = false;
        autoBuzzer     = false;

        if (baruError) {
          masukModeManual(waktuSekarang, "Sensor DHT22 gagal membaca");
        }
        perluPublishSegera = true;
      }
    } else {
      if (sensorError) {
        logSerial("[INFO] Sensor DHT22 kembali normal.");
      }
      errorBerturutan = 0;
      sensorError     = false;
      pernahBacaValid = true;
      suhu            = bacaSuhu;
      lembab          = bacaLembab;

      if (!modeManual) {
        evaluasiLogikaOtomatis();
      }
      perluPublishSegera = true;
    }
  }

  // =======================================================================
  // 6. AUTO-KEMBALI KE KONTROL OTOMATIS JIKA WI-FI PUTUS ATAU WEB DITUTUP
  // =======================================================================
  if (modeManual) {
    bool jaringanTerhubung = (WiFi.status() == WL_CONNECTED) && mqttTerhubung;
    if (!jaringanTerhubung) {
      kembaliKeModeOtomatis("Wi-Fi / Broker terputus");
      perluPublishSegera = true;
    } else if (waktuSekarang - waktuHeartbeatWebTerakhir >= TIMEOUT_HEARTBEAT_WEB) {
      kembaliKeModeOtomatis("Web ditutup / tidak ada heartbeat");
      perluPublishSegera = true;
    }
  }

  // =======================================================================
  // 7. TENTUKAN STATUS AKHIR AKTUATOR & EKSEKUSI KE RELAY + BUZZER
  // =======================================================================
  if (modeManual) {
    statusKipas  = manualKipas;
    statusFogger = manualFogger;
    statusBuzzer = manualBuzzer;
  } else if (sensorError) {
    statusKipas  = false;
    statusFogger = false;
    statusBuzzer = false;
  } else {
    statusKipas  = autoKipas;
    statusFogger = (!isMalam && autoKipas) ? false : autoFogger;
    statusBuzzer = autoBuzzer;
  }

  // Kirim snapshot data terbaru ke Core 0 jika ada perubahan atau siklus DHT22
  if (perluPublishSegera) {
    portENTER_CRITICAL(&mux);
    snapError       = sensorError;
    snapManual      = modeManual;
    snapMalam       = isMalam;
    snapSuhu        = suhu;
    snapLembab      = lembab;
    snapKipas       = statusKipas;
    snapFogger      = statusFogger;
    snapBuzzer      = statusBuzzer;
    snapCfgSeq      = cfgSeq;
    snapCfgOk       = cfgOk;
    strcpy(snapCfgBagian, cfgBagian);
    snapKOn         = suhuKipasOn;
    snapKOff        = suhuKipasOff;
    snapFOn         = lembabFogOn;
    snapFOff        = lembabFogOff;
    snapAOn         = suhuAlarmOn;
    snapAOff        = suhuAlarmOff;
    adaDataBaruMQTT = true;
    portEXIT_CRITICAL(&mux);
  }

  digitalWrite(PIN_RELAY1, statusKipas  ? RELAY_ON : RELAY_OFF);
  digitalWrite(PIN_RELAY2, statusFogger ? RELAY_ON : RELAY_OFF);

  if (statusBuzzer) {
    if (!kondisiBeep && waktuBuzzerSebelumnya == 0) {
      kondisiBeep = true;
      waktuBuzzerSebelumnya = waktuSekarang;
      digitalWrite(PIN_BUZZER, HIGH);
    } else if (waktuSekarang - waktuBuzzerSebelumnya >= INTERVAL_BUZZER) {
      waktuBuzzerSebelumnya = waktuSekarang;
      kondisiBeep = !kondisiBeep;
      digitalWrite(PIN_BUZZER, kondisiBeep ? HIGH : LOW);
    }
  } else {
    kondisiBeep = false;
    waktuBuzzerSebelumnya = 0;
    digitalWrite(PIN_BUZZER, LOW);
  }

  // =======================================================================
  // 8. UPDATE TAMPILAN LCD 16x2 (TETAP SEPERTI SEKARANG) & SERIAL MONITOR
  // =======================================================================
  if (waktuSekarang - waktuLCDSebelumnya >= INTERVAL_LCD) {
    waktuLCDSebelumnya = waktuSekarang;

    const char* statusTeksFog = statusFogger
      ? "ON"
      : ((!modeManual && !sensorError && !isMalam && statusKipas) ? "HLD" : "OFF");
    char indikatorMQTT = mqttTerhubung ? ' ' : '!';

    if (lcdSiap) {
      if (sensorError) {
        char barisErr2[17];
        snprintf(barisErr2, sizeof(barisErr2), "Cek Kabel GPIO%-2d", PIN_DHT);
        cetakBarisLCD(0, "ERR: Sensor DHT");
        cetakBarisLCD(1, barisErr2);
      } else {
        int lembabBulat = (int)lroundf(lembab);
        if (lembabBulat < 0) lembabBulat = 0;
        if (lembabBulat > 100) lembabBulat = 100;

        const char* teksMode = isMalam ? "ML" : "SG";
        char baris1[20];
        if (lembabBulat >= 100) {
          snprintf(baris1, sizeof(baris1), "T:%4.1fC H100%%%c%s", suhu, indikatorMQTT, teksMode);
        } else {
          snprintf(baris1, sizeof(baris1), "T:%4.1fC H:%2d%%%c%s",
                   suhu, lembabBulat, indikatorMQTT, teksMode);
        }
        cetakBarisLCD(0, baris1);

        char baris2[20];
        snprintf(baris2, sizeof(baris2), "K:%-3sF:%-3s B:%-3s",
                 statusKipas ? "ON" : "OFF",
                 statusTeksFog,
                 statusBuzzer ? "ON" : "OFF");
        cetakBarisLCD(1, baris2);
      }
    }

    logSerial(
      "[EMQX:%s][%s] %s | Suhu: %.1fC | Lembab: %.1f%% || KPS: %s | FOG: %s | BZR: %s%s",
      mqttTerhubung ? "OK" : "OFF",
      modeManual ? "MANUAL" : "OTOMATIS",
      isMalam ? "MALAM" : "SIANG",
      suhu,
      lembab,
      statusKipas ? "ON" : "OFF",
      statusTeksFog,
      statusBuzzer ? "ON" : "OFF",
      sensorError ? " [SENSOR GAGAL]" : ""
    );
  }
}