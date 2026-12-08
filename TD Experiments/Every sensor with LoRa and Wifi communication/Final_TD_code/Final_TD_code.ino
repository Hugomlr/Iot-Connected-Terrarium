//LIBRARIES
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BME680.h"
#include "HT_SSD1306Wire.h"
#include <math.h>
#include <RadioLib.h>
#include <WiFi.h>
#include <PubSubClient.h>

// PINS CONFIGURATION

// Sensors
#define MQ9_PIN 2 // MQ9 gas sensor
#define HALL_PIN 3 // Hall effect sensor analog output A0
#define led_blanche 4 // White LED controlled via MQTT
#define I2C_SDA 42 // I2C SDA for screen, TMG3993, BME680, and IR sensor
#define I2C_SCL 41 // I2C SCL for screen, TMG3993, BME680, and IR sensor
#define TMG_ADDR 0x39 // TMG3993 I2C address
#define MLX_ADDR 0x5A // MLX90614 IR temperature sensor I2C address

// TMG3993 : LIGHT SENSOR
#define TMG_ATIME 0xC0 // Integration time register value
#define TMG_ATIME_CYCLES 64 // Integration cycles count
#define TMG_AGAIN 1.0f // Analog gain multiplier
#define TMG_LUX_COEF 10.0f // Lux conversion factor
#define TMG_LUX_MAX 1000.0f // Maximum lux reference

// OLED
#define SDA_OLED 17 // OLED SDA pin
#define SCL_OLED 18 // OLED SCL pin
#define RST_OLED 21 // OLED reset pin

// Pressure
#define SEALEVELPRESSURE_HPA 1013.25f // Reference sea-level pressure

// MQ-9
#define MQ9_VCC 5.0f // MQ9 supply voltage (V)
#define MQ9_RL 10000.0f // Load resistor value (ohms)
#define MQ9_DIVIDER 1.5f // Voltage divider ratio on A0
#define MQ9_CLEAN_AIR_RATIO 9.6f // Rs/R0 ratio in clean air
#define MQ9_CALIB_SAMPLES 50 // Calibration sample count
#define MQ9_OVERSAMPLE 16 // Oversampling count

// Hall
#define HALL_OVERSAMPLE 16 // Oversampling count
#define HALL_CALIB_SAMPLES 64 // Calibration sample count

// Intervals
#define TMG_INTERVAL 200 // Light read interval (ms)
#define BME_INTERVAL 3000 // BME680 read interval (ms)
#define MQ9_INTERVAL 500 // MQ9 read interval (ms)
#define HALL_INTERVAL 50 // Hall read interval (ms)
#define IR_INTERVAL 500 // IR read interval (ms)
#define DISPLAY_INTERVAL 50 // OLED refresh interval (ms)
#define DEMO_DURATION 10000 // Demo screen duration (ms)
#define LORA_INTERVAL 10000 // LoRa publish interval (ms)
#define MQTT_INTERVAL 3000 // MQTT publish interval (ms)
#define MQTT_RECONNECT_INTERVAL 2000 // MQTT reconnect retry interval (ms)

#define NB_DEMO_MODES 5 // Number of display pages

// LoRa
#define LoRa_NSS 8 // LoRa SPI chip select
#define LoRa_SCK 9 // LoRa SPI clock
#define LoRa_MOSI 10 // LoRa SPI MOSI
#define LoRa_MISO 11 // LoRa SPI MISO
#define LoRa_RST 12 // LoRa reset pin
#define LoRa_BUSY 13 // LoRa busy pin
#define DIO1 14 // LoRa DIO1 interrupt pin

#define FREQUENCE 868.1 // LoRa frequency (MHz)
#define SF 7 // LoRa spreading factor
#define GROUPE "G1" // Group identifier

// WIFI
const char* ssid = "OnePlus 13"; // WiFi SSID
const char* password = "Telemetrie"; // WiFi password

// MQTT
const char* mqtt_server = "10.71.98.12"; // MQTT broker IP
const int mqtt_port = 1883; // MQTT broker port
const char* mqtt_topic = "heltec/donnees"; // MQTT telemetry topic
const char* mqtt_topic_led = "heltec/led"; // MQTT LED control topic

WiFiClient espClient; // WiFi client instance
PubSubClient mqttClient(espClient); // MQTT client instance

unsigned long lastMQTT = 0; // Last MQTT publish timestamp
unsigned long lastMQTTReconnect = 0; // Last MQTT reconnect attempt timestamp

int mqttReadingID = 0; // MQTT message counter

//OBJECTS

//Lora
SX1262 radio = new Module(LoRa_NSS,DIO1,LoRa_RST,LoRa_BUSY); // LoRa transceiver instance

//I²C wire
static SSD1306Wire display(0x3c,500000,SDA_OLED,SCL_OLED,GEOMETRY_128_64,RST_OLED); // OLED display instance
Adafruit_BME680 bme(&Wire1); // BME680 sensor instance

// GLOBAL VARIABLES

// LoRa
bool loraOk = false; // LoRa init status
unsigned long lastLoRa = 0; // Last LoRa transmit timestamp
int readingID = 0; // LoRa packet counter
String LoRaMessage; // Formatted LoRa payload

// Sensors
bool tmgOk = false; // TMG3993 status
bool bmeOk = false; // BME680 status
bool bmeHasData = false; // BME680 valid data flag
bool bmeReading = false; // BME680 async read state

// TMG3993 (light)
uint16_t clearRaw = 0; // Raw clear channel value
float luxValue = 0; // Estimated illuminance (lux)
float lightPercent = 0; // Brightness percentage (0-100%)

// MQ-9
float mq9Mv = 0; // Measured pin voltage (mV)
float mq9Rs = 0; // Sensor resistance (ohms)
float mq9R0 = 0; // Clean air baseline resistance (ohms)
float mq9Ratio = 0; // Rs / R0 ratio
float mq9Ppm = 0; // Estimated CO concentration (ppm)
bool mq9Calibrated = false; // Calibration status flag

// Hall
float hallMv = 0; // Raw Hall voltage (mV)
float hallBaseMv = 0; // Zero-field baseline voltage (mV)
float hallDeltaMv = 0; // Voltage delta from baseline (mV)

// Infrared temperature
bool irOk = false; // MLX90614 status
float irObjectTemp = 0; // Target object temperature (C)

// Display
int demoMode = 0; // Active display mode index
unsigned long lastDraw = 0; // Last screen draw timestamp
unsigned long lastMode = 0; // Last mode switch timestamp

// BME
unsigned long lastBmeStart = 0; // Last BME measurement start timestamp
uint32_t bmeEndTime = 0; // Expected BME measurement completion time

// WIFI FUNCTIONS
void connectWiFi() {
  Serial.print("Connecting to WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) { delay(500); Serial.print("."); }
  Serial.println();
  Serial.println("WiFi connected!");
  Serial.print("IP address: "); Serial.println(WiFi.localIP());
  Serial.print("SSID: "); Serial.println(WiFi.SSID());
  Serial.print("IP: "); Serial.println(WiFi.localIP());
  Serial.print("Gateway: "); Serial.println(WiFi.gatewayIP());
  Serial.print("RSSI: "); Serial.println(WiFi.RSSI());
}

// MQTT FUNCTIONS

// Handle incoming MQTT messages
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String message;
  for (unsigned int i = 0; i < length; i++) { message += (char)payload[i]; }
  message.trim();
  message.toUpperCase();
  Serial.print("MQTT received ["); Serial.print(topic); Serial.print("]: "); Serial.println(message);
  if (String(topic) == mqtt_topic_led) {
    if (message == "ON" || message == "1" || message == "TRUE") {
      digitalWrite(led_blanche, HIGH);
      Serial.println("LED ON");
    } else if (message == "OFF" || message == "0" || message == "FALSE") {
      digitalWrite(led_blanche, LOW);
      Serial.println("LED OFF");
    } else { Serial.println("LED: unknown command (use ON / OFF)"); }
  }
}

void reconnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (mqttClient.connected()) return;
  unsigned long now = millis();
  if (now - lastMQTTReconnect < MQTT_RECONNECT_INTERVAL) { return; }
  lastMQTTReconnect = now;
  Serial.print("Connecting to MQTT...");
  String clientId = "ESP32-" + String(GROUPE);
  bool connected = mqttClient.connect(clientId.c_str()); // Anonymous connection
  if (connected) {
    Serial.println("connected!");
    mqttClient.subscribe(mqtt_topic_led); // Subscribe to LED topic
    Serial.print("Subscribed to "); Serial.println(mqtt_topic_led);
  } else { Serial.print("failed, state="); Serial.println(mqttClient.state()); }
}

// BME680 ALTITUDE HELPER

float bmeAltitude() 
  {
  return 44330.0f * (1.0f -powf((bme.pressure / 100.0f) / SEALEVELPRESSURE_HPA,0.1903f));
  }

// MQTT PUBLISH

void publishMQTT() {
  if (!mqttClient.connected()) return;
  unsigned long now = millis();
  if (now - lastMQTT < MQTT_INTERVAL) return;
  lastMQTT = now;
  float temp = bmeHasData ? bme.temperature : 0.0f; // Default to 0 if no data
  float hum  = bmeHasData ? bme.humidity : 0.0f;
  float pres = bmeHasData ? (bme.pressure / 100.0f) : 0.0f;
  float gas  = bmeHasData ? (bme.gas_resistance / 1000.0f) : 0.0f;
  float alt  = bmeHasData ? bmeAltitude() : 0.0f;
  String payload = "{"; // Build JSON payload for MQTT
  payload += "\"group\":\"" + String(GROUPE) + "\",";
  payload += "\"id\":" + String(mqttReadingID) + ",";
  payload += "\"temperature\":" + String(temp, 2) + ",";
  payload += "\"humidity\":" + String(hum, 2) + ",";
  payload += "\"pressure\":" + String(pres, 2) + ",";
  payload += "\"gas\":" + String(gas, 2) + ",";
  payload += "\"altitude\":" + String(alt, 2) + ",";
  payload += "\"lux\":" + String(luxValue, 1) + ",";
  payload += "\"luminosite\":" + String(lightPercent, 1) + ",";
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
  } else { Serial.println("MQTT publish failed"); }
}

// TMG3993 : LIGHT SENSOR

void TMG(bool init = false) {
  static unsigned long lastRead = 0;
  if (init) { // Initialize sensor registers
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(0x80);
    Wire1.write(0x01); // Power ON
    if (Wire1.endTransmission() != 0) { tmgOk = false; return; }
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(0x81);
    Wire1.write(TMG_ATIME);
    if (Wire1.endTransmission() != 0) { tmgOk = false; return; }
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(0x8F);
    Wire1.write(0x00); // Gain x1
    if (Wire1.endTransmission() != 0) { tmgOk = false; return; }
    Wire1.beginTransmission(TMG_ADDR);
    Wire1.write(0x80);
    Wire1.write(0x03); // Enable ALS
    if (Wire1.endTransmission() != 0) { tmgOk = false; return; }
    delay(250);
    tmgOk = true;
    return;
  }
  if (!tmgOk || millis() - lastRead < TMG_INTERVAL) return;
  lastRead = millis();
  Wire1.beginTransmission(TMG_ADDR); // Check status register
  Wire1.write(0x93);
  if (Wire1.endTransmission(false) != 0) return;
  if (Wire1.requestFrom((uint8_t)TMG_ADDR, (uint8_t)1) != 1) return;
  uint8_t status = Wire1.read();
  if (!(status & 0x01)) return;
  Wire1.beginTransmission(TMG_ADDR); // Read clear channel
  Wire1.write(0x94);
  if (Wire1.endTransmission(false) != 0) return;
  if (Wire1.requestFrom((uint8_t)TMG_ADDR, (uint8_t)2) != 2) return;
  uint8_t lowByte = Wire1.read();
  uint8_t highByte = Wire1.read();
  clearRaw = ((uint16_t)highByte << 8) | lowByte;
  luxValue = (float)clearRaw / TMG_LUX_COEF; // Compute lux
  if (luxValue > TMG_LUX_MAX) luxValue = TMG_LUX_MAX;
  lightPercent = (luxValue / TMG_LUX_MAX) * 100.0f; // Compute brightness %
  if (lightPercent > 100.0f) lightPercent = 100.0f;
  if (lightPercent < 0.0f) lightPercent = 0.0f;
}

// BME680

void initBME() {
  Serial.println("Initializing BME680...");
  bmeOk = bme.begin(0x77);
  if (!bmeOk) { bmeOk = bme.begin(0x76); }
  if (!bmeOk) { Serial.println("BME680 not detected"); return; }
  Serial.println("BME680 intialized");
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
    if (bmeEndTime == 0) { lastBmeStart = now; return; }
    bmeReading = true;
    lastBmeStart = now;
  }
  if (bmeReading && (int32_t)(now - bmeEndTime) >= 0) {
    bmeReading = false;
    if (bme.endReading()) { bmeHasData = true; }
  }
}

// MQ-9 : GAS SENSOR

// Read averaged AO voltage before divider (V)
float mq9ReadVout() {
  uint32_t acc = 0;
  for (int i = 0; i < MQ9_OVERSAMPLE; i++) { acc += analogReadMilliVolts(MQ9_PIN); }
  mq9Mv = (float)acc / MQ9_OVERSAMPLE;
  return (mq9Mv / 1000.0f) * MQ9_DIVIDER;
}

// Compute sensor resistance Rs from output voltage
float mq9ComputeRs(float vout) {
  if (vout < 0.01f) return 0;
  if (vout >= MQ9_VCC) vout = MQ9_VCC - 0.01f;
  return ((MQ9_VCC - vout) / vout) * MQ9_RL;
}

// Calibrate baseline R0 in clean air
void mq9Calibrate() {
  float sum = 0;
  for (int i = 0; i < MQ9_CALIB_SAMPLES; i++) { sum += mq9ComputeRs(mq9ReadVout()); delay(20); }
  float rsAir = sum / MQ9_CALIB_SAMPLES;
  if (rsAir > 0) {
    mq9R0 = rsAir / MQ9_CLEAN_AIR_RATIO;
    mq9Calibrated = true;
    Serial.print("MQ9 R0 = "); Serial.println(mq9R0);
  } else { Serial.println("MQ9 calibration failed"); }
}

// Update and return CO estimate (ppm)
float mq9_gaz_sensor() {
  static unsigned long lastRead = 0;
  unsigned long now = millis();
  if (now - lastRead < MQ9_INTERVAL) return mq9Ppm;
  lastRead = now;
  float vout = mq9ReadVout();
  mq9Rs = mq9ComputeRs(vout);
  if (!mq9Calibrated || mq9R0 <= 0 || mq9Rs <= 0) { mq9Ratio = 0; mq9Ppm = 0; return mq9Ppm; }
  mq9Ratio = mq9Rs / mq9R0;
  mq9Ppm = 599.65f * powf(mq9Ratio, -2.244f); // CO power curve approximation
  if (mq9Ppm < 0) mq9Ppm = 0;
  if (mq9Ppm > 10000) mq9Ppm = 10000;
  return mq9Ppm;
}

// HALL EFFECT : MAGNETIC SENSOR

float hallReadMv() {
  uint32_t acc = 0;
  for (int i = 0; i < HALL_OVERSAMPLE; i++) { acc += analogReadMilliVolts(HALL_PIN); }
  return (float)acc / HALL_OVERSAMPLE;
}

// Measure baseline voltage with no magnet
void hallCalibrate() {
  float sum = 0;
  for (int i = 0; i < HALL_CALIB_SAMPLES; i++) { sum += hallReadMv(); delay(5); }
  hallBaseMv = sum / HALL_CALIB_SAMPLES;
  Serial.print("Hall base = "); Serial.print(hallBaseMv); Serial.println(" mV");
}

// Update and return voltage delta from baseline
float Effet_hall_sensor() {
  static unsigned long lastRead = 0;
  unsigned long now = millis();
  if (now - lastRead < HALL_INTERVAL) return hallDeltaMv;
  lastRead = now;
  hallMv = hallReadMv();
  hallDeltaMv = hallMv - hallBaseMv;
  if (fabsf(hallDeltaMv) < 3.0f) hallDeltaMv = 0; // Deadband around zero
  return hallDeltaMv;
}

// INFRARED TEMPERATURE : MLX90614

// Read 16-bit RAM register and convert to Celsius
bool mlxReadTemp(uint8_t reg, float &tempC) {
  Wire1.beginTransmission(MLX_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)MLX_ADDR, (uint8_t)3) != 3) return false;
  uint8_t lo = Wire1.read();
  uint8_t hi = Wire1.read();
  Wire1.read(); // Ignore PEC byte
  uint16_t raw = ((uint16_t)hi << 8) | lo;
  if (raw & 0x8000) return false; // Error flag bit
  tempC = raw * 0.02f - 273.15f;
  return true;
}

void initIR() {
  Wire1.beginTransmission(MLX_ADDR);
  irOk = (Wire1.endTransmission() == 0);
  Serial.println(irOk ? "MLX90614 detected" : "MLX90614 not detected");
}

// Update and return target object temperature
float temperature_infrarouge() {
  static unsigned long lastRead = 0;
  if (!irOk) return irObjectTemp;
  unsigned long now = millis();
  if (now - lastRead < IR_INTERVAL) return irObjectTemp;
  lastRead = now;
  float t;
  if (mlxReadTemp(0x07, t)) { irObjectTemp = t; } // 0x07 is Tobj1 register
  return irObjectTemp;
}

// LORA

// Initialize LoRa over SPI
void startLoRA() {SPI.begin(LoRa_SCK,LoRa_MISO,LoRa_MOSI,LoRa_NSS);
  int etat = radio.begin(FREQUENCE);
  if (etat == RADIOLIB_ERR_NONE) 
  {
    radio.setSpreadingFactor(SF);
    loraOk = true;
    Serial.println("LoRa initialized");
  } 
  else { Serial.print("LoRa initialization failed: "); Serial.println(etat); }
}

// CSV format: group,id,temp,hum,pres,gas,alt,lux,light%,mq9,ir,hall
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
    String(luxValue, 0) + "," +
    String(lightPercent, 1) + "," +
    String(mq9Ppm, 1) + "," +
    String(irObjectTemp, 2) + "," +
    String(hallDeltaMv, 1);
  int state = radio.transmit(LoRaMessage);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println("LoRa transmitted:");
    Serial.println(LoRaMessage);
    readingID++;
  } else { Serial.print("LoRa transmission failed: "); Serial.println(state); }
}

// OLED DISPLAY

void showTMG() {
  display.drawString(0, 0, "TMG3993 - Light");
  if (!tmgOk) { display.drawString(0, 25, "Sensor ERROR"); return; }
  display.drawString(0,18,"Lux: " + String(luxValue, 0) + " lx");
  display.drawString(0,30,"Brightness: " + String(lightPercent, 0) + " %");
  display.drawString(0,42,"Raw clear: " + String(clearRaw));
}

void showBME() {
  display.drawString(0, 0, "BME680");
  if (!bmeOk) { display.drawString(0, 25, "Sensor not detected"); return; }
  if (!bmeHasData) { display.drawString(0, 25, "Waiting for data..."); return; }
  display.drawString(0,15,"Temp: " + String(bme.temperature, 1) + " C");
  display.drawString(0,27,"Humidity: " + String(bme.humidity, 1) + " %");
  display.drawString(0,39,"Pressure: " + String(bme.pressure / 100.0f, 1));
  display.drawString(0,51,"Gas: " + String(bme.gas_resistance / 1000.0f, 1) + " k");
}

void show_mq9_gaz_sensor() {
  display.drawString(0, 0, "MQ-9 - Gas (CO)");
  if (!mq9Calibrated) {
    display.drawString(0, 25, "Not calibrated");
    display.drawString(0, 40, "Vout: " + String(mq9Mv, 0) + " mV");
    return;
  }
  display.drawString(0,18,"CO: " + String(mq9Ppm, 1) + " ppm");
  display.drawString(0,30,"Rs/R0: " + String(mq9Ratio, 2));
  display.drawString(0,42,"Vout: " + String(mq9Mv, 0) + " mV");
}

void show_effet_hall_sensor() {
  display.drawString(0, 0, "Hall effect");
  display.drawString(0,18,"Raw: " + String(hallMv, 0) + " mV");
  display.drawString(0,30,"Delta: " + String(hallDeltaMv, 1) + " mV");
  String state;
  if (hallDeltaMv > 0) { state = "Field: pole +"; }
  else if (hallDeltaMv < 0) { state = "Field: pole -"; }
  else { state = "No field"; }
  display.drawString(0, 44, state);
}

void show_tmp_infrarouge() {
  display.drawString(0, 0, "IR Temperature");
  if (!irOk) { display.drawString(0, 25, "Sensor not detected"); return; }
  display.drawString(0,22,"Object: " + String(irObjectTemp, 1) + " C");
  display.drawString(0,40,"MLX90614");
}

//SETUP
void setup() {
  Serial.begin(115200); // Serial baud rate
  pinMode(Vext, OUTPUT); // Enable external power rail
  digitalWrite(Vext, LOW);
  pinMode(led_blanche, OUTPUT); // White LED output
  digitalWrite(led_blanche, LOW);
  delay(100);
  connectWiFi(); // Connect to WiFi
  mqttClient.setServer(mqtt_server, mqtt_port); // Configure MQTT broker
  mqttClient.setCallback(mqttCallback); // Set MQTT message callback
  mqttClient.setBufferSize(512); // Set MQTT buffer size
  reconnectMQTT(); // Initial MQTT connection
  display.init(); // Initialize OLED display
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);
  analogReadResolution(12); // 12-bit ADC resolution
  analogSetPinAttenuation(HALL_PIN, ADC_11db); // Hall ADC attenuation
  analogSetPinAttenuation(MQ9_PIN, ADC_11db); // MQ9 ADC attenuation
  Wire1.begin(I2C_SDA, I2C_SCL); // Initialize secondary I2C bus
  TMG(true); // Init light sensor
  initBME(); // Init BME680 sensor
  initIR(); // Init IR sensor
  hallCalibrate(); // Calibrate Hall zero baseline
  mq9Calibrate(); // Calibrate MQ9 clean air baseline
  lastBmeStart = millis() - BME_INTERVAL; // Trigger immediate first BME read
  startLoRA(); // Init LoRa transceiver
  Serial.println("------------------------");
  Serial.println("SYSTEM INITIALIZED");
  Serial.println("------------------------");
}

// LOOP

void loop() {
  if (WiFi.status() != WL_CONNECTED) { connectWiFi(); } // Maintain WiFi connection
  if (!mqttClient.connected()) { reconnectMQTT(); } // Maintain MQTT connection
  mqttClient.loop(); // Process MQTT traffic
  TMG(); // Read light sensor
  readBME(); // Read BME680 sensor
  Effet_hall_sensor(); // Read Hall sensor
  mq9_gaz_sensor(); // Read MQ9 sensor
  temperature_infrarouge(); // Read IR sensor
  publishMQTT(); // Publish telemetry via MQTT
  sendReadings(); // Transmit telemetry via LoRa
  unsigned long now = millis();
  if (now - lastDraw >= DISPLAY_INTERVAL) { // Refresh OLED screen
    lastDraw = now;
    display.clear();
    display.setColor(WHITE);
    if (demoMode == 0) showTMG();
    if (demoMode == 1) showBME();
    if (demoMode == 2) show_mq9_gaz_sensor();
    if (demoMode == 3) show_effet_hall_sensor();
    if (demoMode == 4) show_tmp_infrarouge();
    display.display();
  }
  if (now - lastMode >= DEMO_DURATION) { // Cycle display page
    lastMode = now;
    demoMode = (demoMode + 1) % NB_DEMO_MODES;
  }
}
