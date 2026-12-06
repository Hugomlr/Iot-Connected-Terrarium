#include <SPI.h>
#include <RadioLib.h>
#include "HT_SSD1306Wire.h"

#define SDA_OLED 17
#define SCL_OLED 18
#define RST_OLED 21

#define LoRa_NSS  8
#define LoRa_SCK  9
#define LoRa_MOSI 10
#define LoRa_MISO 11
#define LoRa_RST  12
#define LoRa_BUSY 13
#define LoRa_DIO1 14

#define FREQUENCE 868.1
#define SF        7

#define NB_VALEURS 7
#define CHANGE_MS  3000

SX1262 radio = new Module(LoRa_NSS, LoRa_DIO1, LoRa_RST, LoRa_BUSY);
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);

const char* noms[NB_VALEURS]   = {"Temperature", "Humidite", "Pression", "Gaz", "Altitude", "Proximite", "BPM"};
const char* unites[NB_VALEURS] = {"C", "%", "hPa", "kOhm", "m", "", "bpm"};
String valeurs[NB_VALEURS];

int courant = 0;
unsigned long dernierChange = 0;
String numero = "";

String morceau(String texte, int n) {
  int debut = 0;
  for (int i = 0; i < n; i++) {
    debut = texte.indexOf(',', debut) + 1;
    if (debut == 0) return "";
  }
  int fin = texte.indexOf(',', debut);
  if (fin == -1) fin = texte.length();
  return texte.substring(debut, fin);
}

void afficher() {
  display.clear();
  display.setColor(WHITE);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  display.setFont(ArialMT_Plain_10);
  display.drawString(0, 0, String(noms[courant]) + "   (msg " + numero + ")");

  display.setFont(ArialMT_Plain_24);
  if (valeurs[courant] == "") {
    display.drawString(0, 24, "--");
  } else {
    display.drawString(0, 24, valeurs[courant] + " " + unites[courant]);
  }
  display.display();
}

void setup() {
  Serial.begin(115200);

  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
  delay(100);

  display.init();

  SPI.begin(LoRa_SCK, LoRa_MISO, LoRa_MOSI, LoRa_NSS);
  int etat = radio.begin(FREQUENCE);
  if (etat != RADIOLIB_ERR_NONE) {
    Serial.printf("LoRa erreur %d\n", etat);
    while (true) delay(10);
  }
  radio.setSpreadingFactor(SF);
  radio.startReceive();

  pinMode(LoRa_DIO1, INPUT);

  afficher();
}

void loop() {
  if (digitalRead(LoRa_DIO1)) {
    String message;
    int etat = radio.readData(message);

    if (etat == RADIOLIB_ERR_NONE) {
      Serial.println("Recu : " + message);
      numero = morceau(message, 0);
      for (int i = 0; i < NB_VALEURS; i++) {
        valeurs[i] = morceau(message, i + 1);
      }
    }
    radio.startReceive();
  }

  if (millis() - dernierChange >= CHANGE_MS) {
    dernierChange = millis();
    courant = (courant + 1) % NB_VALEURS;
  }

  afficher();
  delay(50);
}
