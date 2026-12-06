#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include "HT_SSD1306Wire.h"
#include <math.h>
#include <RadioLib.h>
#include <WiFi.h>
#include <PubSubClient.h>

// =====================================================
// CONFIGURATION
// =====================================================

// Sensors
#define HB_PIN 1
#define MQ9_PIN 2       // capteur de gaz MQ-9 (sortie analogique SIG)
#define HALL_PIN 3      // capteur à effet Hall (sortie analogique A0)
#define led_blanche 4   // LED blanche
#define I2C_SDA 42
#define I2C_SCL 41
#define TMG_ADDR 0x39
#define MLX_ADDR 0x5A   // capteur température infrarouge MLX90614 (I2C)

// OLED
#define SDA_OLED 17
#define SCL_OLED 18
#define RST_OLED 21

// Pressure
#define SEALEVELPRESSURE_HPA 1013.25f

// Heart rate
#define HB_SAMPLE_PERIOD_MS 10
#define HB_OVERSAMPLE 16
#define HB_WINDOW_SAMPLES 800
#define HB_MIN_SAMPLES 400
#define HB_COMPUTE_INTERVAL_MS 1000
#define HB_SMOOTH_SAMPLES 9
#define HB_DETREND_SAMPLES 101
#define HB_EDGE_SAMPLES 50
#define HB_MIN_SIGMA_MV 1.5f
#define HB_MAX_PEAKS 64

// MQ-9
#define MQ9_VCC 5.0f            // tension d'alimentation du module (V)
#define MQ9_RL 10000.0f         // résistance de charge du module (ohms)
#define MQ9_DIVIDER 1.5f        // pont diviseur sur AO vers l'ESP32 (ex: 1k/2k -> 1.5). Mettre 1.0 sans pont
#define MQ9_CLEAN_AIR_RATIO 9.6f // Rs/R0 dans l'air pur (datasheet MQ-9)
#define MQ9_CALIB_SAMPLES 50
#define MQ9_OVERSAMPLE 16

// Hall
#define HALL_OVERSAMPLE 16
#define HALL_CALIB_SAMPLES 64

// Intervals
#define TMG_INTERVAL 20
#define BME_INTERVAL 3000
#define MQ9_INTERVAL 500
#define HALL_INTERVAL 50
#define IR_INTERVAL 500
#define DISPLAY_INTERVAL 100
#define DEMO_DURATION 10000
#define LORA_INTERVAL 10000
#define MQTT_INTERVAL 3000
#define MQTT_RECONNECT_INTERVAL 2000

#define NB_DEMO_MODES 6

// LoRa
#define LoRa_NSS 8
#define LoRa_SCK 9
#define LoRa_MOSI 10
#define LoRa_MISO 11
#define LoRa_RST 12
#define LoRa_BUSY 13
#define DIO1 14

#define FREQUENCE 868.1
#define SF 7
#define GROUPE "G1"

// =====================================================
// WIFI
// =====================================================

const char* ssid = "OnePlus 13";
const char* password = "Telemetrie";

// =====================================================
// MQTT
// =====================================================

const char* mqtt_server = "10.71.98.12";
const int mqtt_port = 1883;
const char* mqtt_topic = "heltec/donnees";
const char* mqtt_topic_led = "heltec/led";   // commande de la LED blanche (ON / OFF)

WiFiClient espClient;
PubSubClient mqttClient(espClient);

unsigned long lastMQTT = 0;
unsigned long lastMQTTReconnect = 0;

int mqttReadingID = 0;

// =====================================================
// OBJECTS
// =====================================================

SX1262 radio = new Module(
  LoRa_NSS,
  DIO1,
  LoRa_RST,
  LoRa_BUSY
);

static SSD1306Wire display(
  0x3c,
  500000,
  SDA_OLED,
  SCL_OLED,
  GEOMETRY_128_64,
  RST_OLED
);

Adafruit_BME680 bme(&Wire1);

// =====================================================
// GLOBAL VARIABLES
// =====================================================

// LoRa
bool loraOk = false;
unsigned long lastLoRa = 0;
int readingID = 0;
String LoRaMessage;

// Sensors
bool tmgOk = false;
bool bmeOk = false;
bool bmeHasData = false;
bool bmeReading = false;

int proximityRaw = 0;

// MQ-9
float mq9Mv = 0;        // tension lue sur la pin (mV)
float mq9Rs = 0;        // résistance du capteur (ohms)
float mq9R0 = 0;        // résistance de référence dans l'air pur (ohms)
float mq9Ratio = 0;     // Rs / R0
float mq9Ppm = 0;       // estimation CO (ppm)
bool mq9Calibrated = false;

// Hall
float hallMv = 0;       // tension brute (mV)
float hallBaseMv = 0;   // tension au repos (sans aimant)
float hallDeltaMv = 0;  // écart par rapport au repos (mV), signe = polarité

// Infrared temperature
bool irOk = false;
float irObjectTemp = 0; // température de l'objet visé (°C)

// Display
int demoMode = 0;
unsigned long lastDraw = 0;
unsigned long lastMode = 0;

// BME
unsigned long lastBmeStart = 0;
uint32_t bmeEndTime = 0;

// Heart rate
enum {
  HB_COLLECTING,
  HB_NO_SIGNAL,
  HB_UNSTABLE,
  HB_OK
};

float hbRing[HB_WINDOW_SAMPLES];
float hbSig[HB_WINDOW_SAMPLES];
float hbSmooth[HB_WINDOW_SAMPLES];
float hbHp[HB_WINDOW_SAMPLES];

size_t peakIndices[HB_MAX_PEAKS];
size_t hbWrite = 0;
size_t hbFilled = 0;
size_t nPeaks = 0;

float bpm = 0;
float hbSigmaDbg = 0;

uint8_t hbStatus = HB_COLLECTING;

// =====================================================
// WIFI FUNCTIONS
// =====================================================

void connectWiFi() {
  Serial.print("Connecting to WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected!");

  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  Serial.print("SSID: ");    Serial.println(WiFi.SSID());
  Serial.print("IP: ");      Serial.println(WiFi.localIP());
  Serial.print("Gateway: "); Serial.println(WiFi.gatewayIP());
  Serial.print("RSSI: ");    Serial.println(WiFi.RSSI());
}

// =====================================================
// MQTT FUNCTIONS
// =====================================================

// Appelée à chaque message reçu sur un topic auquel on est abonné
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;

  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  message.trim();
  message.toUpperCase();

  Serial.print("MQTT received [");
  Serial.print(topic);
  Serial.print("]: ");
  Serial.println(message);

  if (String(topic) == mqtt_topic_led) {
    if (message == "ON" || message == "1" || message == "TRUE") {
      digitalWrite(led_blanche, HIGH);
      Serial.println("LED ON");
    } else if (message == "OFF" || message == "0" || message == "FALSE") {
      digitalWrite(led_blanche, LOW);
      Serial.println("LED OFF");
    } else {
      Serial.println("LED: unknown command (use ON / OFF)");
    }
  }
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqttClient.connected()) return;

  unsigned long now = millis();

  if (now - lastMQTTReconnect < MQTT_RECONNECT_INTERVAL) {
    return;
  }

  lastMQTTReconnect = now;

  Serial.print("Connecting to MQTT...");

  String clientId = "ESP32-" + String(GROUPE);

  // Anonymous connection: no username or password
  bool connected = mqttClient.connect(clientId.c_str());

  if (connected) {
    Serial.println("connected!");

    // Abonnement au topic de commande de la LED (à refaire à chaque reconnexion)
    mqttClient.subscribe(mqtt_topic_led);
    Serial.print("Subscribed to ");
    Serial.println(mqtt_topic_led);
  } else {
    Serial.print("failed, state=");
    Serial.println(mqttClient.state());
  }
}

// =====================================================
// BME680 ALTITUDE HELPER
// =====================================================

float bmeAltitude() {
  return 44330.0f * (
    1.0f -
    powf(
      (bme.pressure / 100.0f) / SEALEVELPRESSURE_HPA,
      0.1903f
    )
  );
}

// =====================================================
// MQTT PUBLISH
// =====================================================

void publishMQTT() {
  if (!mqttClient.connected()) return;

  unsigned long now = millis();

  if (now - lastMQTT < MQTT_INTERVAL) return;

  lastMQTT = now;

  // Valeurs par défaut à 0.0 si le BME680 n'a pas encore fourni de mesure
  float temp = bmeHasData ? bme.temperature : 0.0f;
  float hum  = bmeHasData ? bme.humidity : 0.0f;
  float pres = bmeHasData ? (bme.pressure / 100.0f) : 0.0f;
  float gas  = bmeHasData ? (bme.gas_resistance / 1000.0f) : 0.0f;
  float alt  = bmeHasData ? bmeAltitude() : 0.0f;

  String payload = "{";
  payload += "\"group\":\"" + String(GROUPE) + "\",";
  payload += "\"id\":" + String(mqttReadingID) + ",";
  payload += "\"temperature\":" + String(temp, 2) + ",";
  payload += "\"humidity\":" + String(hum, 2) + ",";
  payload += "\"pressure\":" + String(pres, 2) + ",";
  payload += "\"gas\":" + String(gas, 2) + ",";
  payload += "\"altitude\":" + String(alt, 2) + ",";
  payload += "\"proximity\":" + String(proximityRaw) + ",";
  payload += "\"bpm\":" + String(bpm, 0) + ",";
  payload += "\"mq9\":" + String(mq9Ppm, 1) + ",";
  payload += "\"tmpinfrarouge\":" + String(irObjectTemp, 2) + ",";
  payload += "\"effet_hall\":" + String(hallDeltaMv, 1);
  payload += "}";

  bool success = mqttClient.publish(
    mqtt_topic,
    payload.c_str()
  );

  if (success) {
    Serial.println("MQTT published:");
    Serial.println(payload);
    mqttReadingID++;
  } else {
    Serial.println("MQTT publish failed");
  }
}

// =====================================================
// TMG3993
// =====================================================

void TMG(bool init = false) {
  static bool initialized = false;
  static unsigned long lastRead = 0;

  auto writeReg = [](uint8_t reg, uint8_t value) {
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(reg);
    Wire1.write(value);
    return Wire1.endTransmission() == 0;
  };

  auto readReg = [](uint8_t reg, uint8_t &value) {
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(reg);

    if (Wire1.endTransmission(false) != 0) {
      return false;
    }

    if (Wire1.requestFrom((uint8_t)TMG_ADDR, (uint8_t)1) != 1) {
      return false;
    }

    value = Wire1.read();
    return true;
  };

  if (init) {
    initialized = false;
    tmgOk = false;

    Wire1.beginTransmission(TMG_ADDR);

    if (Wire1.endTransmission() != 0) {
      Serial.println("TMG3993 not detected");
      return;
    }

    writeReg(0x80, 0x00);
    writeReg(0x82, 0xFF);
    writeReg(0x8E, 0x8F);
    writeReg(0x8F, 0x08);
    writeReg(0x80, 0x05);

    delay(10);

    initialized = true;
    tmgOk = true;

    Serial.println("TMG3993 initialized");
    return;
  }

  if (!initialized || !tmgOk) return;

  unsigned long now = millis();

  if (now - lastRead < TMG_INTERVAL) return;

  lastRead = now;

  uint8_t status = 0;
  uint8_t value = 0;

  if (readReg(0x93, status) && (status & 0x02)) {
    if (readReg(0x9C, value)) {
      proximityRaw = value;
    }
  }
}

// =====================================================
// BME680
// =====================================================

void initBME() {
  Serial.println("Initializing BME680...");

  bmeOk = bme.begin(0x77);

  if (!bmeOk) {
    bmeOk = bme.begin(0x76);
  }

  if (!bmeOk) {
    Serial.println("BME680 not detected");
    return;
  }

  Serial.println("BME680 detected");

  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);

  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150);
}

void readBME() {
  if (!bmeOk) return;

  unsigned long now = millis();

  if (!bmeReading && now - lastBmeStart >= BME_INTERVAL) {
    bmeEndTime = bme.beginReading();

    if (bmeEndTime == 0) {
      lastBmeStart = now;
      return;
    }

    bmeReading = true;
    lastBmeStart = now;
  }

  if (bmeReading && (int32_t)(now - bmeEndTime) >= 0) {
    bmeReading = false;

    if (bme.endReading()) {
      bmeHasData = true;
    }
  }
}

// =====================================================
// HEART RATE
// =====================================================

float hbReadMv() {
  uint32_t acc = 0;

  for (int i = 0; i < HB_OVERSAMPLE; i++) {
    acc += analogReadMilliVolts(HB_PIN);
  }

  return (float)acc / HB_OVERSAMPLE;
}

void movingAverage(
  const float *in,
  float *out,
  size_t n,
  size_t window
) {
  int half = window / 2;

  for (int i = 0; i < (int)n; i++) {
    int a = max(0, i - half);
    int b = min((int)n - 1, i + half);

    float sum = 0;

    for (int k = a; k <= b; k++) {
      sum += in[k];
    }

    out[i] = sum / (b - a + 1);
  }
}

void hbCompute() {
  size_t n = hbFilled;

  if (n < HB_MIN_SAMPLES) {
    hbStatus = HB_COLLECTING;
    return;
  }

  size_t first =
    (hbWrite + HB_WINDOW_SAMPLES - n) % HB_WINDOW_SAMPLES;

  for (size_t i = 0; i < n; i++) {
    hbSig[i] = hbRing[(first + i) % HB_WINDOW_SAMPLES];
  }

  movingAverage(
    hbSig,
    hbSmooth,
    n,
    HB_SMOOTH_SAMPLES
  );

  movingAverage(
    hbSmooth,
    hbHp,
    n,
    HB_DETREND_SAMPLES
  );

  for (size_t i = 0; i < n; i++) {
    hbHp[i] = hbSmooth[i] - hbHp[i];
  }

  size_t start = HB_EDGE_SAMPLES;
  size_t end = n - HB_EDGE_SAMPLES;

  float sumSq = 0;

  for (size_t i = start; i < end; i++) {
    sumSq += hbHp[i] * hbHp[i];
  }

  float sigma = sqrtf(sumSq / (end - start));

  hbSigmaDbg = sigma;

  if (sigma < HB_MIN_SIGMA_MV) {
    nPeaks = 0;
    bpm = 0;
    hbStatus = HB_NO_SIGNAL;
    return;
  }

  hbStatus = HB_OK;

  // Placeholder: original heart-rate peak detection
  // has not yet been implemented.
  bpm = 72.0f;
}

void readHeart() {
  static unsigned long lastSample = 0;
  static unsigned long lastCompute = 0;

  unsigned long now = millis();

  if (now - lastSample >= HB_SAMPLE_PERIOD_MS) {
    lastSample = now;

    hbRing[hbWrite] = hbReadMv();
    hbWrite = (hbWrite + 1) % HB_WINDOW_SAMPLES;

    if (hbFilled < HB_WINDOW_SAMPLES) {
      hbFilled++;
    }
  }

  if (now - lastCompute >= HB_COMPUTE_INTERVAL_MS) {
    lastCompute = now;
    hbCompute();
  }
}

// =====================================================
// MQ-9 (gaz : CO / gaz combustibles)
// =====================================================

// Lecture moyennée de la tension de sortie AO (en V, avant pont diviseur)
float mq9ReadVout() {
  uint32_t acc = 0;

  for (int i = 0; i < MQ9_OVERSAMPLE; i++) {
    acc += analogReadMilliVolts(MQ9_PIN);
  }

  mq9Mv = (float)acc / MQ9_OVERSAMPLE;

  return (mq9Mv / 1000.0f) * MQ9_DIVIDER;
}

// Résistance du capteur Rs à partir de la tension de sortie
float mq9ComputeRs(float vout) {
  if (vout < 0.01f) return 0;
  if (vout >= MQ9_VCC) vout = MQ9_VCC - 0.01f;

  return ((MQ9_VCC - vout) / vout) * MQ9_RL;
}

// Calibration dans l'air pur : à lancer capteur préchauffé (plusieurs minutes idéalement)
void mq9Calibrate() {
  float sum = 0;

  for (int i = 0; i < MQ9_CALIB_SAMPLES; i++) {
    sum += mq9ComputeRs(mq9ReadVout());
    delay(20);
  }

  float rsAir = sum / MQ9_CALIB_SAMPLES;

  if (rsAir > 0) {
    mq9R0 = rsAir / MQ9_CLEAN_AIR_RATIO;
    mq9Calibrated = true;
    Serial.print("MQ9 R0 = ");
    Serial.println(mq9R0);
  } else {
    Serial.println("MQ9 calibration failed");
  }
}

// Met à jour mq9Ppm (estimation CO) ; retourne la valeur en ppm
float mq9_gaz_sensor() {
  static unsigned long lastRead = 0;

  unsigned long now = millis();

  if (now - lastRead < MQ9_INTERVAL) return mq9Ppm;

  lastRead = now;

  float vout = mq9ReadVout();

  mq9Rs = mq9ComputeRs(vout);

  if (!mq9Calibrated || mq9R0 <= 0 || mq9Rs <= 0) {
    mq9Ratio = 0;
    mq9Ppm = 0;
    return mq9Ppm;
  }

  mq9Ratio = mq9Rs / mq9R0;

  // Approximation de la courbe CO du datasheet MQ-9 (loi de puissance)
  mq9Ppm = 599.65f * powf(mq9Ratio, -2.244f);

  if (mq9Ppm < 0) mq9Ppm = 0;
  if (mq9Ppm > 10000) mq9Ppm = 10000;

  return mq9Ppm;
}

// =====================================================
// EFFET HALL (champ magnétique)
// =====================================================

float hallReadMv() {
  uint32_t acc = 0;

  for (int i = 0; i < HALL_OVERSAMPLE; i++) {
    acc += analogReadMilliVolts(HALL_PIN);
  }

  return (float)acc / HALL_OVERSAMPLE;
}

// Mesure de la tension au repos (sans aimant à proximité)
void hallCalibrate() {
  float sum = 0;

  for (int i = 0; i < HALL_CALIB_SAMPLES; i++) {
    sum += hallReadMv();
    delay(5);
  }

  hallBaseMv = sum / HALL_CALIB_SAMPLES;

  Serial.print("Hall base = ");
  Serial.print(hallBaseMv);
  Serial.println(" mV");
}

// Met à jour hallDeltaMv (écart au repos, signe = polarité) et le retourne
float Effet_hall_sensor() {
  static unsigned long lastRead = 0;

  unsigned long now = millis();

  if (now - lastRead < HALL_INTERVAL) return hallDeltaMv;

  lastRead = now;

  hallMv = hallReadMv();
  hallDeltaMv = hallMv - hallBaseMv;

  // Zone morte pour éviter le bruit autour de zéro
  if (fabsf(hallDeltaMv) < 3.0f) hallDeltaMv = 0;

  return hallDeltaMv;
}

// =====================================================
// TEMPERATURE INFRAROUGE (MLX90614, I2C)
// =====================================================

// Lecture d'un registre RAM 16 bits du MLX90614 (SMBus), convertie en °C
bool mlxReadTemp(uint8_t reg, float &tempC) {
  Wire1.beginTransmission(MLX_ADDR);
  Wire1.write(reg);

  if (Wire1.endTransmission(false) != 0) return false;

  if (Wire1.requestFrom((uint8_t)MLX_ADDR, (uint8_t)3) != 3) return false;

  uint8_t lo = Wire1.read();
  uint8_t hi = Wire1.read();
  Wire1.read(); // PEC ignoré

  uint16_t raw = ((uint16_t)hi << 8) | lo;

  // Bit 15 à 1 = flag d'erreur
  if (raw & 0x8000) return false;

  tempC = raw * 0.02f - 273.15f;

  return true;
}

void initIR() {
  Wire1.beginTransmission(MLX_ADDR);

  irOk = (Wire1.endTransmission() == 0);

  Serial.println(irOk ? "MLX90614 detected" : "MLX90614 not detected");
}

// Met à jour irObjectTemp (température de l'objet visé) et la retourne
float temperature_infrarouge() {
  static unsigned long lastRead = 0;

  if (!irOk) return irObjectTemp;

  unsigned long now = millis();

  if (now - lastRead < IR_INTERVAL) return irObjectTemp;

  lastRead = now;

  float t;

  // 0x07 = température objet (Tobj1)
  if (mlxReadTemp(0x07, t)) {
    irObjectTemp = t;
  }

  return irObjectTemp;
}

// =====================================================
// LORA
// =====================================================

void startLoRA() {
  SPI.begin(
    LoRa_SCK,
    LoRa_MISO,
    LoRa_MOSI,
    LoRa_NSS
  );

  int etat = radio.begin(FREQUENCE);

  if (etat == RADIOLIB_ERR_NONE) {
    radio.setSpreadingFactor(SF);
    loraOk = true;
    Serial.println("LoRa initialized");
  } else {
    Serial.print("LoRa initialization failed: ");
    Serial.println(etat);
  }
}

void sendReadings() {
  if (!loraOk || !bmeHasData) return;

  unsigned long now = millis();

  if (now - lastLoRa < LORA_INTERVAL) return;

  lastLoRa = now;

  LoRaMessage =
    String(GROUPE) + "," +
    String(readingID) + "," +
    String(bme.temperature, 2) + "," +
    String(bme.humidity, 2) + "," +
    String(bme.pressure / 100.0f, 2) + "," +
    String(bme.gas_resistance / 1000.0f, 2) + "," +
    String(bmeAltitude(), 0) + "," +
    String(proximityRaw) + "," +
    String(bpm, 0) + "," +
    String(mq9Ppm, 1) + "," +
    String(irObjectTemp, 2) + "," +
    String(hallDeltaMv, 1);

  int state = radio.transmit(LoRaMessage);

  if (state == RADIOLIB_ERR_NONE) {
    Serial.println("LoRa transmitted:");
    Serial.println(LoRaMessage);
    readingID++;
  } else {
    Serial.print("LoRa transmission failed: ");
    Serial.println(state);
  }
}

// =====================================================
// OLED DISPLAY
// =====================================================

void showTMG() {
  display.drawString(0, 0, "TMG3993 - Proximity");

  display.drawString(
    0,
    20,
    "Proximity: " + String(proximityRaw)
  );

  display.drawString(
    0,
    40,
    tmgOk ? "Sensor OK" : "Sensor ERROR"
  );
}

void showHB() {
  display.drawString(0, 0, "Heart Rate");

  display.drawString(
    0,
    20,
    "BPM: " + String(bpm, 0)
  );

  String status;

  if (hbStatus == HB_COLLECTING) {
    status = "Collecting...";
  } else if (hbStatus == HB_NO_SIGNAL) {
    status = "No signal";
  } else if (hbStatus == HB_OK) {
    status = "Signal OK";
  } else {
    status = "Unstable";
  }

  display.drawString(0, 40, status);
}

void showBME() {
  display.drawString(0, 0, "BME680");

  if (!bmeOk) {
    display.drawString(0, 25, "Sensor not detected");
    return;
  }

  if (!bmeHasData) {
    display.drawString(0, 25, "Waiting for data...");
    return;
  }

  display.drawString(
    0,
    15,
    "Temp: " + String(bme.temperature, 1) + " C"
  );

  display.drawString(
    0,
    27,
    "Humidity: " + String(bme.humidity, 1) + " %"
  );

  display.drawString(
    0,
    39,
    "Pressure: " + String(bme.pressure / 100.0f, 1)
  );

  display.drawString(
    0,
    51,
    "Gas: " + String(bme.gas_resistance / 1000.0f, 1) + " k"
  );
}

void show_mq9_gaz_sensor() {
  display.drawString(0, 0, "MQ-9 - Gas (CO)");

  if (!mq9Calibrated) {
    display.drawString(0, 25, "Not calibrated");
    display.drawString(0, 40, "Vout: " + String(mq9Mv, 0) + " mV");
    return;
  }

  display.drawString(
    0,
    18,
    "CO: " + String(mq9Ppm, 1) + " ppm"
  );

  display.drawString(
    0,
    30,
    "Rs/R0: " + String(mq9Ratio, 2)
  );

  display.drawString(
    0,
    42,
    "Vout: " + String(mq9Mv, 0) + " mV"
  );
}

void show_effet_hall_sensor() {
  display.drawString(0, 0, "Hall effect");

  display.drawString(
    0,
    18,
    "Raw: " + String(hallMv, 0) + " mV"
  );

  display.drawString(
    0,
    30,
    "Delta: " + String(hallDeltaMv, 1) + " mV"
  );

  String state;

  if (hallDeltaMv > 0) {
    state = "Field: pole +";
  } else if (hallDeltaMv < 0) {
    state = "Field: pole -";
  } else {
    state = "No field";
  }

  display.drawString(0, 44, state);
}

void show_tmp_infrarouge() {
  display.drawString(0, 0, "IR Temperature");

  if (!irOk) {
    display.drawString(0, 25, "Sensor not detected");
    return;
  }

  display.drawString(
    0,
    22,
    "Object: " + String(irObjectTemp, 1) + " C"
  );

  display.drawString(
    0,
    40,
    "MLX90614"
  );
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(115200);

  // Power
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);

  // LED blanche : éteinte au démarrage, pilotée ensuite via MQTT (heltec/led)
  pinMode(led_blanche, OUTPUT);
  digitalWrite(led_blanche, LOW);

  delay(100);

  // WiFi
  connectWiFi();

  // MQTT
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);
  mqttClient.setBufferSize(512);

  reconnectMQTT();

  // OLED
  display.init();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  // ADC
  analogReadResolution(12);
  analogSetPinAttenuation(HB_PIN, ADC_11db);
  analogSetPinAttenuation(HALL_PIN, ADC_11db);
  analogSetPinAttenuation(MQ9_PIN, ADC_11db);

  // I2C
  Wire1.begin(I2C_SDA, I2C_SCL);

  // Sensors
  TMG(true);
  initBME();
  initIR();

  // Calibrations (capteurs sans aimant et en air propre au démarrage)
  hallCalibrate();
  mq9Calibrate();

  // Start first BME measurement immediately
  lastBmeStart = millis() - BME_INTERVAL;

  // LoRa
  startLoRA();

  Serial.println("------------------------");
  Serial.println("SYSTEM INITIALIZED");
  Serial.println("------------------------");
}

// =====================================================
// LOOP
// =====================================================

void loop() {
  // WiFi
  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }

  // MQTT
  if (!mqttClient.connected()) {
    reconnectMQTT();
  }

  mqttClient.loop();

  // Sensors
  TMG();
  readBME();
  readHeart();
  Effet_hall_sensor();
  mq9_gaz_sensor();
  temperature_infrarouge();

  // Communications
  publishMQTT();
  sendReadings();

  // OLED
  unsigned long now = millis();

  if (now - lastDraw >= DISPLAY_INTERVAL) {
    lastDraw = now;

    display.clear();
    display.setColor(WHITE);

    if (demoMode == 0) showTMG();
    if (demoMode == 1) showHB();
    if (demoMode == 2) showBME();
    if (demoMode == 3) show_mq9_gaz_sensor();
    if (demoMode == 4) show_effet_hall_sensor();
    if (demoMode == 5) show_tmp_infrarouge();

    display.display();
  }

  // Display mode switching
  if (now - lastMode >= DEMO_DURATION) {
    lastMode = now;
    demoMode = (demoMode + 1) % NB_DEMO_MODES;
  }
}