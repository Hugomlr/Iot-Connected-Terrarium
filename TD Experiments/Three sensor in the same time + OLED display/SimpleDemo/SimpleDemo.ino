//LIBRARIES
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include "Seeed_TMG3993.h"
#include "HT_SSD1306Wire.h"
#define SDA_OLED 17 // OLED SDA pin
#define SCL_OLED 18 // OLED SCL pin
#define RST_OLED 21 // OLED reset pin
static SSD1306Wire display(0x3c, 400000, 21, 22, GEOMETRY_128_64, RST_OLED); // OLED display instance

// SETTINGS
#define HB_PIN 1 // Heartbeat analog pin
#define I2C_SDA 42 // I2C SDA pin
#define I2C_SCL 41 // I2C SCL pin
#define SEALEVELPRESSURE_HPA (1013.25) // Reference sea-level pressure
#define BME_INTERVAL 1000 // BME680 read interval (ms)
#define DISPLAY_INTERVAL 100 // OLED refresh interval (ms)
#define DEMO_DURATION 10000 // Demo screen duration (ms)

// HEARTBEAT SENSOR
#define HB_SAMPLE_PERIOD_MS    10 // 100 Hz sample period
#define HB_WINDOW_SAMPLES      800 // 8 s sliding window
#define HB_MIN_SAMPLES         400 // 4 s samples before first calculation
#define HB_COMPUTE_INTERVAL_MS 1000 // BPM recalculation interval (ms)
#define HB_SMOOTH_SAMPLES      9 // Smoothing window (~90 ms)
#define HB_DETREND_SAMPLES     101 // Baseline detrend window (~1 s)
#define HB_EDGE_SAMPLES        50 // Ignored edge samples (half of detrend window)
#define HB_RECENT_SAMPLES      200 // Recent 2 s window for fast finger detection
#define HB_MIN_SIGMA_MV        1.5f // Minimum signal sigma threshold (mV)
#define HB_PEAK_THRESHOLD_K    0.35f // Peak threshold multiplier
#define HB_MIN_PEAK_DIST       30 // Minimum peak distance (300 ms / max 200 BPM)
#define HB_MIN_INTERVAL_MS     300 // Minimum valid beat interval (ms)
#define HB_MAX_INTERVAL_MS     1500 // Maximum valid beat interval (ms)
#define HB_MIN_INTERVALS       3 // Minimum regular intervals for valid BPM
#define HB_MAX_PEAKS           64 // Maximum detected peaks buffer size
enum { HB_COLLECTING = 0, HB_NO_SIGNAL, HB_UNSTABLE, HB_OK }; // Heartbeat state codes

float hbRing[HB_WINDOW_SAMPLES]; // Raw heartbeat history (mV)
size_t hbWrite = 0; // Ring buffer write index
size_t hbFilled = 0; // Number of samples in ring buffer
float hbSig[HB_WINDOW_SAMPLES]; // Linear copy of window
float hbSmooth[HB_WINDOW_SAMPLES]; // Smoothed signal
float hbHp[HB_WINDOW_SAMPLES]; // Detrended signal centered around zero
size_t peakIndices[HB_MAX_PEAKS]; // Detected peak indices

volatile size_t nPeaks = 0; // Latest peak count for OLED
volatile float bpm = 0; // Latest BPM value for OLED
volatile uint8_t hbStatus = HB_COLLECTING; // Current heartbeat status
volatile float hbSigmaDbg = 0; // Debug sigma value for serial output

// TMG3993 : PROXIMITY SENSOR
TMG3993 tmg3993; // TMG3993 sensor instance
bool tmgOk = false; // TMG3993 init status
int proximityRaw = 0; // Raw proximity reading

// BME680 : ENVIRONMENTAL SENSOR
Adafruit_BME680 bme(&Wire1); // BME680 sensor instance
bool bmeOk = false; // BME680 init status
bool bmeReading = false; // BME680 async read state
bool bmeHasData = false; // BME680 valid data flag
unsigned long bmeEndTime = 0; // Expected BME read completion time
unsigned long lastBmeStart = 0; // Last BME read start timestamp

// OLED DISPLAY
typedef void (*Demo)(void); // Display page function type
int demoMode = 0; // Active display page index
unsigned long timeSinceLastModeSwitch = 0; // Last page switch timestamp
unsigned long lastDraw = 0; // Last OLED refresh timestamp

// Enable external power rail
void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

// HEARTBEAT SIGNAL PROCESSING
// Centered moving average with reduced window at edges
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

// Compute heart rate (BPM) from sliding window
static void hbCompute() {
  size_t n = hbFilled;
  if (n < HB_MIN_SAMPLES) { hbStatus = HB_COLLECTING; return; }

  size_t first = (hbWrite + HB_WINDOW_SAMPLES - n) % HB_WINDOW_SAMPLES; // Linearize ring buffer
  for (size_t i = 0; i < n; i++) hbSig[i] = hbRing[(first + i) % HB_WINDOW_SAMPLES];

  movingAverage(hbSig, hbSmooth, n, HB_SMOOTH_SAMPLES); // Smooth signal
  movingAverage(hbSmooth, hbHp, n, HB_DETREND_SAMPLES); // Estimate slow baseline drift
  for (size_t i = 0; i < n; i++) hbHp[i] = hbSmooth[i] - hbHp[i]; // Remove baseline drift

  size_t start = HB_EDGE_SAMPLES; // Ignore unreliable edges
  size_t end = n - HB_EDGE_SAMPLES;

  float sumSq = 0;
  for (size_t i = start; i < end; i++) sumSq += hbHp[i] * hbHp[i];
  float sigma = sqrtf(sumSq / (float)(end - start)); // Window RMS amplitude

  size_t rs = (end - start > HB_RECENT_SAMPLES) ? end - HB_RECENT_SAMPLES : start;
  float sumSqR = 0;
  for (size_t i = rs; i < end; i++) sumSqR += hbHp[i] * hbHp[i];
  float sigmaRecent = sqrtf(sumSqR / (float)(end - rs)); // Recent window RMS amplitude
  hbSigmaDbg = sigmaRecent;

  if (sigmaRecent < HB_MIN_SIGMA_MV) { // No finger or signal too weak
    nPeaks = 0;
    bpm = 0;
    hbStatus = HB_NO_SIGNAL;
    return;
  }

  float thr = HB_PEAK_THRESHOLD_K * sigma; // Peak detection threshold
  size_t count = 0;
  for (size_t i = start + 1; i + 1 < end; i++) {
    float v = hbHp[i];
    if (v > thr && v >= hbHp[i - 1] && v > hbHp[i + 1]) {
      if (count > 0 && (i - peakIndices[count - 1]) < HB_MIN_PEAK_DIST) {
        if (v > hbHp[peakIndices[count - 1]]) peakIndices[count - 1] = i; // Keep higher peak if too close
      } else if (count < HB_MAX_PEAKS) { peakIndices[count++] = i; }
    }
  }
  nPeaks = count;

  float iv[HB_MAX_PEAKS]; // Inter-beat intervals (ms)
  size_t m = 0;
  for (size_t k = 1; k < count; k++) {
    float ms = (float)(peakIndices[k] - peakIndices[k - 1]) * HB_SAMPLE_PERIOD_MS;
    if (ms >= HB_MIN_INTERVAL_MS && ms <= HB_MAX_INTERVAL_MS) iv[m++] = ms;
  }
  if (m < HB_MIN_INTERVALS) { bpm = 0; hbStatus = HB_UNSTABLE; return; }

  float sorted[HB_MAX_PEAKS]; // Insertion sort for median interval
  for (size_t i = 0; i < m; i++) {
    float v = iv[i];
    size_t j = i;
    while (j > 0 && sorted[j - 1] > v) { sorted[j] = sorted[j - 1]; j--; }
    sorted[j] = v;
  }
  float median = sorted[m / 2];

  float sum = 0; // Average intervals within 25% of median
  size_t c = 0;
  for (size_t i = 0; i < m; i++) {
    if (fabsf(iv[i] - median) <= 0.25f * median) { sum += iv[i]; c++; }
  }
  if (c < HB_MIN_INTERVALS) { bpm = 0; hbStatus = HB_UNSTABLE; return; }

  float newBpm = 60000.0f / (sum / (float)c);
  float old = bpm;
  bpm = (old > 0 && fabsf(newBpm - old) < 25.0f) ? 0.6f * old + 0.4f * newBpm : newBpm; // Smooth BPM update
  hbStatus = HB_OK;
}

// Fixed-rate heartbeat sampling task on core 0
void heartbeatTask(void *param) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastCompute = millis();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(HB_SAMPLE_PERIOD_MS));
    hbRing[hbWrite] = (float)analogReadMilliVolts(HB_PIN); // Sample ADC in mV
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

// SETUP
void setup() {
  Serial.begin(115200); // Serial baud rate
  VextON(); // Enable external power rail
  delay(100);
  display.init(); // Initialize OLED display
  display.setFont(ArialMT_Plain_10);
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  analogSetPinAttenuation(HB_PIN, ADC_11db); // Heartbeat ADC attenuation
  xTaskCreatePinnedToCore(heartbeatTask, "heartbeat", 6144, NULL, 2, NULL, 0); // Start heartbeat task on core 0
  Wire1.begin(I2C_SDA, I2C_SCL); // Initialize shared I2C bus
  if (bme.begin()) { // Initialize BME680 sensor
    bmeOk = true;
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150); // 320*C for 150 ms
  } else { Serial.println(F("Could not find a valid BME680 sensor, check wiring!")); }
  if (tmg3993.initialize()) { // Initialize TMG3993 sensor
    tmgOk = true;
    tmg3993.setupRecommendedConfigForProximity();
    tmg3993.enableEngines(ENABLE_PON | ENABLE_PEN | ENABLE_PIEN);
  } else { Serial.println(F("TMG3993 not found. Check wiring.")); }
}

// NON-BLOCKING SENSOR READS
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
  if (!bmeReading && now - lastBmeStart >= BME_INTERVAL) { // Start async BME measurement
    bmeEndTime = bme.beginReading();
    if (bmeEndTime == 0) { Serial.println(F("Failed to begin reading :(")); lastBmeStart = now; return; }
    bmeReading = true;
    lastBmeStart = now;
  }
  if (bmeReading && now >= bmeEndTime) { // Collect completed BME measurement
    bmeReading = false;
    if (bme.endReading()) {
      bmeHasData = true;
      Serial.printf("T=%.1f C  P=%.1f hPa  H=%.1f %%  Gaz=%.1f kOhm  Alt=%.0f m\n",
                    bme.temperature, bme.pressure / 100.0, bme.humidity,
                    bme.gas_resistance / 1000.0, bme.readAltitude(SEALEVELPRESSURE_HPA));
    } else { Serial.println(F("Failed to complete reading :(")); }
  }
}

// OLED DISPLAY PAGES
void sensor_TMG3993() {
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  if (!tmgOk) { display.drawString(0, 0, "TMG3993 marche pas"); return; }
  display.drawString(0, 0, "Proximity Raw :");
  display.setFont(ArialMT_Plain_24);
  display.drawString(0, 20, String(proximityRaw));
}

void sensor_BME680() {
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  if (!bmeOk) { display.drawString(0, 0, "BME680 marche pas"); return; }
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
    case HB_COLLECTING: display.drawString(0, 32, "Acquisition..."); break;
    case HB_NO_SIGNAL:
      display.drawString(0, 32, "Pas de signal");
      display.drawString(0, 44, "Posez le doigt");
      break;
    case HB_UNSTABLE:
      display.drawString(0, 32, "Signal instable");
      display.drawString(0, 44, "Restez immobile");
      break;
    default: break;
  }
}

Demo demos[] = {sensor_TMG3993, sensor_BME680, Inuino_HB}; // Display page list
const int demoLength = (sizeof(demos) / sizeof(Demo)); // Total display pages

// LOOP
void loop() {
  readTmg(); // Read proximity sensor
  readBme(); // Read BME680 sensor
  unsigned long now = millis();
  if (now - lastDraw >= DISPLAY_INTERVAL) { // Refresh OLED screen
    lastDraw = now;
    display.clear();
    display.setColor(WHITE);
    demos[demoMode]();
    display.display();
  }
  if (now - timeSinceLastModeSwitch > DEMO_DURATION) { // Cycle display page
    demoMode = (demoMode + 1) % demoLength;
    timeSinceLastModeSwitch = now;
  }
}