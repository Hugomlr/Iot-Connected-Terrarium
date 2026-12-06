#define HB_PIN 1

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

      switch (hbStatus) {
        case HB_COLLECTING:
          Serial.println("Acquisition...");
          break;
        case HB_NO_SIGNAL:
          Serial.printf("Pas de signal (sigma=%.1f mV) - posez le doigt\n", (float)hbSigmaDbg);
          break;
        case HB_UNSTABLE:
          Serial.printf("Signal instable (sigma=%.1f mV, pics=%u) - restez immobile\n",
                        (float)hbSigmaDbg, (unsigned)nPeaks);
          break;
        default:
          Serial.printf("BPM=%.0f  (sigma=%.1f mV, pics=%u)\n",
                        (float)bpm, (float)hbSigmaDbg, (unsigned)nPeaks);
          break;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);

  analogSetPinAttenuation(HB_PIN, ADC_11db);
  xTaskCreatePinnedToCore(heartbeatTask, "heartbeat", 6144, NULL, 2, NULL, 0);
}

void loop() {
  delay(1000);
}