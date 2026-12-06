//TMG 3993 Lux and brightness example

#include <Wire.h>

#define I2C_SDA 42
#define I2C_SCL 41
#define TMG_ADDR 0x39

// Registers (command bit 0x80 already included)
#define REG_ENABLE  0x80
#define REG_ATIME   0x81
#define REG_PTIME   0x82
#define REG_PPULSE  0x8E
#define REG_CONTROL 0x8F
#define REG_STATUS  0x93
#define REG_CDATAL  0x94   // clear, then red 0x96, green 0x98, blue 0x9A
#define REG_PDATA   0x9C   // proximity

// Light settings
#define TMG_ATIME        0xC0    // 64 cycles x 2.78 ms = ~178 ms
#define TMG_ATIME_CYCLES 64
#define TMG_AGAIN        1.0f    // light gain 1x
#define TMG_LUX_COEF     10.0f   // calibration factor: adjust with a lux meter
#define TMG_LUX_MAX      1000.0f // lux = 100 % brightness

bool writeReg(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(TMG_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint8_t &value) {
  Wire1.beginTransmission(TMG_ADDR);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)TMG_ADDR, (uint8_t)1) != 1) return false;
  value = Wire1.read();
  return true;
}

// Reads clear, red, green, blue (4 x 16 bits) in one auto-increment read
bool readColors(uint16_t &c, uint16_t &r, uint16_t &g, uint16_t &b) {
  Wire1.beginTransmission(TMG_ADDR);
  Wire1.write(0xA0 | 0x14);   // auto-increment from CDATAL
  if (Wire1.endTransmission(false) != 0) return false;
  if (Wire1.requestFrom((uint8_t)TMG_ADDR, (uint8_t)8) != 8) return false;

  uint8_t buf[8];
  for (int i = 0; i < 8; i++) buf[i] = Wire1.read();

  c = (buf[1] << 8) | buf[0];
  r = (buf[3] << 8) | buf[2];
  g = (buf[5] << 8) | buf[4];
  b = (buf[7] << 8) | buf[6];
  return true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  pinMode(Vext, OUTPUT);       // power for the external sensors on Heltec boards
  digitalWrite(Vext, LOW);
  delay(100);

  Wire1.begin(I2C_SDA, I2C_SCL);

  Wire1.beginTransmission(TMG_ADDR);
  if (Wire1.endTransmission() != 0) {
    Serial.println("TMG3993 not detected, check wiring!");
    while (1) delay(10);
  }

  writeReg(REG_ENABLE, 0x00);       // everything off
  writeReg(REG_ATIME, TMG_ATIME);   // light integration time
  writeReg(REG_PTIME, 0xFF);        // proximity integration time
  writeReg(REG_PPULSE, 0x8F);       // proximity pulses
  writeReg(REG_CONTROL, 0x08);      // proximity gain, light gain 1x
  writeReg(REG_ENABLE, 0x07);       // PON + AEN (light) + PEN (proximity)
  delay(10);

  Serial.println("TMG3993 initialized (proximity + light)");
}

void loop() {
  uint8_t status = 0;

  if (readReg(REG_STATUS, status)) {

    // Proximity: bit 1 = PVALID
    if (status & 0x02) {
      uint8_t prox = 0;
      if (readReg(REG_PDATA, prox)) {
        Serial.print("Proximity: ");
        Serial.print(prox);
      }
    }

    // Light: bit 0 = AVALID
    if (status & 0x01) {
      uint16_t c, r, g, b;
      if (readColors(c, r, g, b)) {
        float integrationMs = 2.78f * TMG_ATIME_CYCLES;
        float lux = ((float)c / (integrationMs * TMG_AGAIN)) * TMG_LUX_COEF;
        float percent = constrain((lux / TMG_LUX_MAX) * 100.0f, 0.0f, 100.0f);

        Serial.print("  | Clear: "); Serial.print(c);
        Serial.print("  R: ");       Serial.print(r);
        Serial.print("  G: ");       Serial.print(g);
        Serial.print("  B: ");       Serial.print(b);
        Serial.print("  | Lux: ");   Serial.print(lux, 0);
        Serial.print("  Brightness: "); Serial.print(percent, 0);
        Serial.print(" %");
      }
    }

    Serial.println();
  }

  delay(200);
}