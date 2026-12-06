#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include "Seeed_TMG3993.h"
#include "HT_SSD1306Wire.h"
#include <SPI.h>
#include <RadioLib.h>
#define SDA_OLED 17
#define SCL_OLED 18
#define RST_OLED 21
static SSD1306Wire display(0x3c, 400000, 21, 22, GEOMETRY_128_64, RST_OLED);

#define HB_PIN 1
#define I2C_SDA 42
#define I2C_SCL 41
#define SEALEVELPRESSURE_HPA (1013.25)
#define BME_INTERVAL 1000
#define DISPLAY_INTERVAL 100
#define DEMO_DURATION 10000

#define HB_SAMPLE_PERIOD_MS    10
#define HB_WINDOW_SAMPLES      800
#define HB_MIN_SAMPLES         400
#define HB_COMPUTE_INTERVAL_MS 1000
#define HB_SMOOTH_SAMPLES      9
#define HB_DETREND_SAMPLES     101
#define HB_EDGE_SAMPLES        50
#define HB_RECENT_SAMPLES      200
#define HB_MIN_SIGMA_MV        1.5f
#define HB_PEAK_THRESHOLD_K    0.35f
#define HB_MIN_PEAK_DIST       30
#define HB_MIN_INTERVAL_MS     300
#define HB_MAX_INTERVAL_MS     1500
#define HB_MIN_INTERVALS       3
#define HB_MAX_PEAKS           64
enum { HB_COLLECTING = 0, HB_NO_SIGNAL, HB_UNSTABLE, HB_OK };

float hbRing[HB_WINDOW_SAMPLES];
size_t hbWrite = 0;
size_t hbFilled = 0;
float hbSig[HB_WINDOW_SAMPLES];
float hbSmooth[HB_WINDOW_SAMPLES];
float hbHp[HB_WINDOW_SAMPLES];
size_t peakIndices[HB_MAX_PEAKS];

volatile size_t nPeaks = 0;
volatile float bpm = 0;
volatile uint8_t hbStatus = HB_COLLECTING;
volatile float hbSigmaDbg = 0;

TMG3993 tmg3993;
bool tmgOk = false;
int proximityRaw = 0;

Adafruit_BME680 bme(&Wire1);
bool bmeOk = false;
bool bmeReading = false;
bool bmeHasData = false;
unsigned long bmeEndTime = 0;
unsigned long lastBmeStart = 0;

typedef void (*Demo)(void);
int demoMode = 0;
unsigned long timeSinceLastModeSwitch = 0;
unsigned long lastDraw = 0;

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

static void movingAverage(const float *in, float *out, size_t n, size_t w) {
  int half = (int)(w / 2);
  for (int i = 0; i < (int)n; i++) {
    int a = max(0, i - half);
    int b = min((int)n - 1, i + half);
    float s = 0;
    for (int k = a; k <= b; k++) s += in[k];
    out[i] = s / (float)(b - a + 1);
  }
}

static void hbCompute() {
  size_t n = hbFilled;
  if (n < HB_MIN_SAMPLES) {
    hbStatus = HB_COLLECTING;
    return;
  }

  size_t first = (hbWrite + HB_WINDOW_SAMPLES - n) % HB_WINDOW_SAMPLES;
  for (size_t i = 0; i < n; i++) hbSig[i] = hbRing[(first + i) % HB_WINDOW_SAMPLES];

  movingAverage(hbSig, hbSmooth, n, HB_SMOOTH_SAMPLES);
  movingAverage(hbSmooth, hbHp, n, HB_DETREND_SAMPLES);
  for (size_t i = 0; i < n; i++) hbHp[i] = hbSmooth[i] - hbHp[i];

  size_t start = HB_EDGE_SAMPLES;
  size_t end = n - HB_EDGE_SAMPLES;

  float sumSq = 0;
  for (size_t i = start; i < end; i++) sumSq += hbHp[i] * hbHp[i];
  float sigma = sqrtf(sumSq / (float)(end - start));

  size_t rs = (end - start > HB_RECENT_SAMPLES) ? end - HB_RECENT_SAMPLES : start;
  float sumSqR = 0;
  for (size_t i = rs; i < end; i++) sumSqR += hbHp[i] * hbHp[i];
  float sigmaRecent = sqrtf(sumSqR / (float)(end - rs));
  hbSigmaDbg = sigmaRecent;

  if (sigmaRecent < HB_MIN_SIGMA_MV) {
    nPeaks = 0;
    bpm = 0;
    hbStatus = HB_NO_SIGNAL;
    return;
  }

  float thr = HB_PEAK_THRESHOLD_K * sigma;
  size_t count = 0;
  for (size_t i = start + 1; i + 1 < end; i++) {
    float v = hbHp[i];
    if (v > thr && v >= hbHp[i - 1] && v > hbHp[i + 1]) {
      if (count > 0 && (i - peakIndices[count - 1]) < HB_MIN_PEAK_DIST) {
        if (v > hbHp[peakIndices[count - 1]]) peakIndices[count - 1] = i;
      } else if (count < HB_MAX_PEAKS) {
        peakIndices[count++] = i;
      }
    }
  }
  nPeaks = count;

  float iv[HB_MAX_PEAKS];
  size_t m = 0;
  for (size_t k = 1; k < count; k++) {
    float ms = (float)(peakIndices[k] - peakIndices[k - 1]) * HB_SAMPLE_PERIOD_MS;
    if (ms >= HB_MIN_INTERVAL_MS && ms <= HB_MAX_INTERVAL_MS) iv[m++] = ms;
  }
  if (m < HB_MIN_INTERVALS) {
    bpm = 0;
    hbStatus = HB_UNSTABLE;
    return;
  }

  float sorted[HB_MAX_PEAKS];
  for (size_t i = 0; i < m; i++) {
    float v = iv[i];
    size_t j = i;
    while (j > 0 && sorted[j - 1] > v) {
      sorted[j] = sorted[j - 1];
      j--;
    }
    sorted[j] = v;
  }
  float median = sorted[m / 2];

  float sum = 0;
  size_t c = 0;
  for (size_t i = 0; i < m; i++) {
    if (fabsf(iv[i] - median) <= 0.25f * median) {
      sum += iv[i];
      c++;
    }
  }
  if (c < HB_MIN_INTERVALS) {
    bpm = 0;
    hbStatus = HB_UNSTABLE;
    return;
  }

  float newBpm = 60000.0f / (sum / (float)c);
  float old = bpm;
  bpm = (old > 0 && fabsf(newBpm - old) < 25.0f) ? 0.6f * old + 0.4f * newBpm : newBpm;
  hbStatus = HB_OK;
}

void heartbeatTask(void *param) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastCompute = millis();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(HB_SAMPLE_PERIOD_MS));

    hbRing[hbWrite] = (float)analogReadMilliVolts(HB_PIN);
    hbWrite = (hbWrite + 1) % HB_WINDOW_SAMPLES;
    if (hbFilled < HB_WINDOW_SAMPLES) hbFilled++;

    uint32_t now = millis();
    if (now - lastCompute >= HB_COMPUTE_INTERVAL_MS) {
      lastCompute = now;
      hbCompute();
      Serial.printf("HB status=%d  sigma=%.1f mV  pics=%u  BPM=%.0f\n",
                    (int)hbStatus, (float)hbSigmaDbg, (unsigned)nPeaks, (float)bpm);
    }
  }
}

#define LoRa_NSS  8
#define LoRa_SCK  9
#define LoRa_MOSI 10
#define LoRa_MISO 11
#define LoRa_RST  12
#define LoRa_BUSY 13
#define LoRa_DIO1 14
#define FREQUENCE 868.1
#define SF        7
#define LORA_INTERVAL 5000

SX1262 radio = new Module(LoRa_NSS, LoRa_DIO1, LoRa_RST, LoRa_BUSY);
bool loraOk = false;
unsigned long lastLoRa = 0;
int loraId = 0;

void startLoRa() {
  SPI.begin(LoRa_SCK, LoRa_MISO, LoRa_MOSI, LoRa_NSS);
  int etat = radio.begin(FREQUENCE);
  if (etat == RADIOLIB_ERR_NONE) {
    radio.setSpreadingFactor(SF);
    loraOk = true;
    Serial.println(F("LoRa OK"));
  } else {
    Serial.printf("LoRa erreur %d\n", etat);
  }
}

void sendLoRa() {
  if (!loraOk || !bmeHasData) return;

  unsigned long now = millis();
  if (now - lastLoRa < LORA_INTERVAL) return;
  lastLoRa = now;

  float b = (hbStatus == HB_OK) ? (float)bpm : 0;

  String msg =
    String(loraId) + "," +
    String(bme.temperature, 1) + "," +
    String(bme.humidity, 1) + "," +
    String(bme.pressure / 100.0, 1) + "," +
    String(bme.gas_resistance / 1000.0, 1) + "," +
    String(bme.readAltitude(SEALEVELPRESSURE_HPA), 0) + "," +
    String(proximityRaw) + "," +
    String(b, 0);

  int etat = radio.transmit(msg);
  if (etat == RADIOLIB_ERR_NONE) {
    Serial.println("LoRa envoye : " + msg);
    loraId++;
  } else {
    Serial.printf("LoRa echec %d\n", etat);
  }
}

void setup() {
  Serial.begin(115200);
  VextON();
  delay(100);

  display.init();
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  analogSetPinAttenuation(HB_PIN, ADC_11db);
  xTaskCreatePinnedToCore(heartbeatTask, "heartbeat", 6144, NULL, 2, NULL, 0);

  Wire1.begin(I2C_SDA, I2C_SCL);

  if (bme.begin()) {
    bmeOk = true;
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
  } else {
    Serial.println(F("Could not find a valid BME680 sensor, check wiring!"));
  }

  if (tmg3993.initialize()) {
    tmgOk = true;
    tmg3993.setupRecommendedConfigForProximity();
    tmg3993.enableEngines(ENABLE_PON | ENABLE_PEN | ENABLE_PIEN);
  } else {
    Serial.println(F("TMG3993 not found. Check wiring."));
  }

  startLoRa();
}

void readTmg() {
  if (!tmgOk) return;
  if (tmg3993.getSTATUS() & STATUS_PVALID) {
    proximityRaw = tmg3993.getProximityRaw();
    tmg3993.clearProximityInterrupts();
  }
}

void readBme() {
  if (!bmeOk) return;
  unsigned long now = millis();

  if (!bmeReading && now - lastBmeStart >= BME_INTERVAL) {
    bmeEndTime = bme.beginReading();
    if (bmeEndTime == 0) {
      Serial.println(F("Failed to begin reading :("));
      lastBmeStart = now;
      return;
    }
    bmeReading = true;
    lastBmeStart = now;
  }

  if (bmeReading && now >= bmeEndTime) {
    bmeReading = false;
    if (bme.endReading()) {
      bmeHasData = true;
      Serial.printf("T=%.1f C  P=%.1f hPa  H=%.1f %%  Gaz=%.1f kOhm  Alt=%.0f m\n",
                    bme.temperature, bme.pressure / 100.0, bme.humidity,
                    bme.gas_resistance / 1000.0, bme.readAltitude(SEALEVELPRESSURE_HPA));
    } else {
      Serial.println(F("Failed to complete reading :("));
    }
  }
}

void sensor_TMG3993() {
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  if (!tmgOk) {
    display.drawString(0, 0, "TMG3993 marche pas");
    return;
  }
  display.drawString(0, 0, "Proximity Raw :");
  display.setFont(ArialMT_Plain_24);
  display.drawString(0, 20, String(proximityRaw));
}

void sensor_BME680() {
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  if (!bmeOk) {
    display.drawString(0, 0, "BME680 marche pas");
    return;
  }
  display.drawString(0, 0,  "Temp : " + String(bme.temperature, 1) + " C");
  display.drawString(0, 12, "Pres : " + String(bme.pressure / 100.0, 1) + " hPa");
  display.drawString(0, 24, "Hum  : " + String(bme.humidity, 1) + " %");
  display.drawString(0, 36, "Gaz  : " + String(bme.gas_resistance / 1000.0, 1) + " kOhm");
  display.drawString(0, 48, "Alt  : " + String(bme.readAltitude(SEALEVELPRESSURE_HPA), 0) + " m");
}

void Inuino_HB() {
  size_t p = nPeaks;
  float b = bpm;
  uint8_t s = hbStatus;

  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 0,  "Pics : " + String((unsigned)p));
  if (s == HB_OK) display.drawString(0, 14, "BPM : " + String(b, 0));
  else            display.drawString(0, 14, "BPM : --");

  switch (s) {
    case HB_COLLECTING:
      display.drawString(0, 32, "Acquisition...");
      break;
    case HB_NO_SIGNAL:
      display.drawString(0, 32, "Pas de signal");
      display.drawString(0, 44, "Posez le doigt");
      break;
    case HB_UNSTABLE:
      display.drawString(0, 32, "Signal instable");
      display.drawString(0, 44, "Restez immobile");
      break;
    default:
      break;
  }
}

Demo demos[] = {sensor_TMG3993, sensor_BME680, Inuino_HB};
const int demoLength = (sizeof(demos) / sizeof(Demo));

void loop() {
  readTmg();
  readBme();
  sendLoRa();

  unsigned long now = millis();

  if (now - lastDraw >= DISPLAY_INTERVAL) {
    lastDraw = now;
    display.clear();
    display.setColor(WHITE);
    demos[demoMode]();
    display.display();
  }

  if (now - timeSinceLastModeSwitch > DEMO_DURATION) {
    demoMode = (demoMode + 1) % demoLength;
    timeSinceLastModeSwitch = now;
  }
}