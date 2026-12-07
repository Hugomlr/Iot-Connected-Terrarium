// TD IoT - Partie 4 : carte RECEPTRICE + serveur web + alertes MQTT
// Version terrarium : affichage de toutes les mesures, LED verte/rouge selon les plages,
// page OLED des capteurs hors plage, detection d'ouverture de porte (capteur Hall)
// et publication des alertes sur le broker MQTT (topic heltec/alerte).
//
// Bibliotheque a installer : PubSubClient (Nick O'Leary)
#include <Wire.h>
#include <SPI.h>
#include <WiFi.h>
#include <WebServer.h>
#include <PubSubClient.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <RadioLib.h>

// ---------- Broches ----------
#define OLED_SDA 17
#define OLED_SCL 18
#define OLED_RST 21
#define VEXT     36
#define led_verte 1
#define led_rouge 2

#define LORA_NSS  8
#define LORA_SCK  9
#define LORA_MOSI 10
#define LORA_MISO 11
#define LORA_RST  12
#define LORA_BUSY 13
#define LORA_DIO1 14

// ---------- Réglages LoRa ----------
#define FREQUENCE 868.1
#define SF        7
#define GROUPE    "G1"

// ---------- Point d'acces WiFi de la carte (serveur web local) ----------
#define WIFI_NOM  "LoRa-Serveur-G1"
#define WIFI_MDP  "12345678"

// ---------- WiFi a rejoindre pour atteindre le broker MQTT (A REMPLIR) ----------
#define WIFI_STA_NOM "NOM_DU_WIFI"
#define WIFI_STA_MDP "MOT_DE_PASSE_DU_WIFI"

// ---------- MQTT ----------
#define MQTT_IP      "10.71.98.12"
#define MQTT_PORT    1883            // port MQTT classique (le HTML utilise 9001 en WebSockets)
#define TOPIC_ALERTE "heltec/alerte"

// ---------- Plages acceptables pour le terrarium (a ajuster selon l'espece) ----------
#define TEMP_MIN     22.0   // °C  (temperature air BME680)
#define TEMP_MAX     30.0
#define HUM_MIN      50.0   // %
#define HUM_MAX      80.0
#define PRES_MIN     980.0  // hPa
#define PRES_MAX     1040.0
#define GAZ_MIN      10.0   // kOhm (BME680 : resistance basse = air charge en composes volatils)
#define GAZ_MAX      1000.0
#define CO2_MIN      0.0    // ppm (capteur de gaz MQ9)
#define CO2_MAX      1000.0
#define TIR_MIN      22.0   // °C  (temperature IR de l'objet vise)
#define TIR_MAX      35.0

// Capteur Hall : |ecart| en mV en dessous de ce seuil = aucun aimant detecte = porte OUVERTE
// (a calibrer en regardant la valeur "Hall" porte fermee puis porte ouverte)
#define HALL_SEUIL_MV 50.0

// ---------- Affichage ----------
#define NB_PAGES        3       // 0 : mesures 1, 1 : mesures 2, 2 : alertes
#define DUREE_PAGE_MS   3000
#define MAX_ALERTES     7

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
Adafruit_SSD1306 ecran(128, 64, &Wire1, OLED_RST);
WebServer serveur(80);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// Dernières valeurs reçues
String numero = "--", temperature = "--", humidite = "--", pression = "--", gaz = "--";
String altitude = "", proximite = "", bpm = "";
String CO2_ppm = "", temp_ir = "", hall = "";
float rssi = 0;
unsigned long dernierMessage = 0;

// Alertes (capteurs hors plage + porte)
String alertes[MAX_ALERTES];
int nbAlertes = 0;
bool porteOuverte = false;

// Page affichée sur l'OLED
int pageCourante = 0;
unsigned long dernierChangementPage = 0;

// MQTT
unsigned long derniereTentativeMqtt = 0;

// Indispensable : volatile pour la variable modifiée dans l'interruption
volatile bool messageRecu = false;

void IRAM_ATTR quandMessageRecu() {
  messageRecu = true;
}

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

// ---------- Verification des plages ----------
void verifier(const char* nom, String val, float mini, float maxi, const char* unite, int dec) {
  if (val.length() == 0 || val == "--") return;
  if (nbAlertes >= MAX_ALERTES) return;
  float v = val.toFloat();
  if (v < mini) {
    alertes[nbAlertes++] = String(nom) + " " + String(v, dec) + unite + " BAS";
  } else if (v > maxi) {
    alertes[nbAlertes++] = String(nom) + " " + String(v, dec) + unite + " HAUT";
  }
}

void mettreAJourLeds() {
  if (dernierMessage == 0) {
    // Rien recu : les deux LED eteintes
    digitalWrite(led_rouge, LOW);
    digitalWrite(led_verte, LOW);
  } else if (nbAlertes > 0) {
    digitalWrite(led_rouge, HIGH);
    digitalWrite(led_verte, LOW);
  } else {
    digitalWrite(led_rouge, LOW);
    digitalWrite(led_verte, HIGH);
  }
}

void evaluerAlertes() {
  nbAlertes = 0;

  // Porte : aucun aimant detecte (ecart Hall quasi nul) = porte ouverte
  porteOuverte = false;
  if (hall.length() > 0 && hall != "--") {
    porteOuverte = fabs(hall.toFloat()) < HALL_SEUIL_MV;
    if (porteOuverte) alertes[nbAlertes++] = "Porte OUVERTE";
  }

  verifier("Temp", temperature, TEMP_MIN, TEMP_MAX, "C",   1);
  verifier("Hum",  humidite,    HUM_MIN,  HUM_MAX,  "%",   1);
  verifier("Pres", pression,    PRES_MIN, PRES_MAX, "hPa", 0);
  verifier("Gaz",  gaz,         GAZ_MIN,  GAZ_MAX,  "k",   1);
  verifier("CO2",  CO2_ppm,     CO2_MIN,  CO2_MAX,  "ppm", 0);
  verifier("IR",   temp_ir,     TIR_MIN,  TIR_MAX,  "C",   1);
  mettreAJourLeds();
}

// ---------- MQTT ----------
void publierAlerte() {
  if (!mqtt.connected()) return;

  String json = "{\"groupe\":\"" + String(GROUPE) + "\"";
  json += ",\"id\":\"" + numero + "\"";
  json += ",\"statut\":\"" + String(nbAlertes > 0 ? "ALERTE" : "OK") + "\"";
  json += ",\"porte\":\"" + String(porteOuverte ? "OUVERTE" : "FERMEE") + "\"";
  json += ",\"alertes\":[";
  for (int i = 0; i < nbAlertes; i++) {
    if (i > 0) json += ",";
    json += "\"" + alertes[i] + "\"";
  }
  json += "]}";

  // retain = true : le tableau de bord recoit la derniere alerte des qu'il se connecte
  bool ok = mqtt.publish(TOPIC_ALERTE, json.c_str(), true);
  Serial.println(String("MQTT ") + TOPIC_ALERTE + (ok ? " <- " : " ECHEC : ") + json);
}

void gererMqtt() {
  if (WiFi.status() != WL_CONNECTED) return;

  if (!mqtt.connected()) {
    if (millis() - derniereTentativeMqtt < 5000) return;
    derniereTentativeMqtt = millis();
    String id = "heltec-recepteur-" + String((uint32_t)ESP.getEfuseMac(), HEX);
    if (mqtt.connect(id.c_str())) {
      Serial.println("MQTT connecte au broker " MQTT_IP);
      if (dernierMessage != 0) publierAlerte();
    } else {
      Serial.println("MQTT echec, code " + String(mqtt.state()));
    }
  } else {
    mqtt.loop();
  }
}

// ---------- Page web ----------
void pageWeb() {
  String page = "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  page += "<meta name='viewport' content='width=device-width, initial-scale=1'>";
  page += "<meta http-equiv='refresh' content='5'>";
  page += "<title>ESP32 LoRa</title>";
  page += "<style>body{font-family:sans-serif;text-align:center;}";
  page += ".val{font-size:1.5em;margin:8px;}";
  page += ".ok{color:green;}.ko{color:red;}</style></head><body>";
  page += "<h1>ESP32 (LoRa + Serveur)</h1>";

  if (dernierMessage == 0) {
    page += "<p>Aucun message recu pour l'instant</p>";
  } else {
    page += "<p>Dernier message : il y a " + String((millis() - dernierMessage) / 1000) + " s";
    page += " (n&deg; " + numero + ")<br>LoRa RSSI : " + String(rssi, 0) + " dBm</p>";

    if (nbAlertes == 0) {
      page += "<p class='val ok'>Terrarium : tout est OK</p>";
    } else {
      page += "<p class='val ko'>Terrarium : " + String(nbAlertes) + " alerte(s)</p>";
      for (int i = 0; i < nbAlertes; i++) page += "<p class='ko'>" + alertes[i] + "</p>";
    }

    page += "<p class='val'>Porte : " + String(porteOuverte ? "OUVERTE" : "fermee") + "</p>";
    page += "<p class='val'>Temperature : " + temperature + " &deg;C</p>";
    page += "<p class='val'>Humidite : " + humidite + " %</p>";
    page += "<p class='val'>Pression : " + pression + " hPa</p>";
    page += "<p class='val'>Gaz : " + gaz + " kOhm</p>";
    if (altitude != "") page += "<p class='val'>Altitude : " + altitude + " m</p>";
    if (proximite != "") page += "<p class='val'>Proximite : " + proximite + "</p>";
    if (bpm != "" && bpm != "0") page += "<p class='val'>Coeur : " + bpm + " bpm</p>";
    page += "<p class='val'>CO2 : " + CO2_ppm + " ppm</p>";
    page += "<p class='val'>Temperature (IR) : " + temp_ir + " &deg;C</p>";
    page += "<p class='val'>Hall value : " + hall + " mV</p>";
  }
  page += "</body></html>";

  serveur.send(200, "text/html", page);
}

// ---------- Ecran OLED ----------
void afficherEcran() {
  ecran.clearDisplay();
  ecran.setCursor(0, 0);

  if (dernierMessage == 0) {
    ecran.println("== LORA RECEPTEUR ==");
    ecran.print("SSID: "); ecran.println(WIFI_NOM);
    ecran.print("IP:   "); ecran.println(WiFi.softAPIP());
    ecran.print("WiFi: "); ecran.println(WiFi.status() == WL_CONNECTED ? "OK" : "...");
    ecran.print("MQTT: "); ecran.println(mqtt.connected() ? "OK" : "...");
    ecran.println("En attente de");
    ecran.println("donnees...");
  } else {
    // Entête : numéro de message, RSSI, numéro de page
    ecran.printf("#%-3s %0.0fdBm  %d/%d\n", numero.c_str(), rssi, pageCourante + 1, NB_PAGES);
    ecran.drawLine(0, 9, 127, 9, SSD1306_WHITE);
    ecran.setCursor(0, 11);

    if (pageCourante == 0) {
      // Page 1 : mesures de l'environnement
      ecran.printf("T:%sC  H:%s%%\n", temperature.c_str(), humidite.c_str());
      ecran.printf("P:%s hPa\n", pression.c_str());
      ecran.printf("Gaz:%s kOhm\n", gaz.c_str());
      ecran.printf("Alt:%s m\n", altitude.c_str());
      ecran.printf("Prox:%s\n", proximite.c_str());
    } else if (pageCourante == 1) {
      // Page 2 : autres capteurs
      ecran.printf("BPM:%s\n", bpm.c_str());
      ecran.printf("CO2:%s ppm\n", CO2_ppm.c_str());
      ecran.printf("T IR:%s C\n", temp_ir.c_str());
      ecran.printf("Hall:%s mV\n", hall.c_str());
      ecran.printf("Porte:%s\n", porteOuverte ? "OUVERTE" : "fermee");
    } else {
      // Page 3 : capteurs hors plage
      if (nbAlertes == 0) {
        ecran.println("Terrarium : OK");
        ecran.println();
        ecran.println("Tous les capteurs");
        ecran.println("sont dans la plage");
      } else {
        ecran.printf("ALERTE (%d) :\n", nbAlertes);
        int aAfficher = min(nbAlertes, 5);   // 5 lignes max a l'ecran
        for (int i = 0; i < aAfficher; i++) {
          ecran.println(alertes[i]);
        }
        if (nbAlertes > aAfficher) ecran.printf("+%d autre(s)\n", nbAlertes - aAfficher);
      }
    }
  }
  ecran.display();
}

void setup() {
  Serial.begin(115200);

  // 1. Activation alimentation (VEXT) et séquence Reset de l'OLED
  pinMode(VEXT, OUTPUT);
  digitalWrite(VEXT, LOW); // Active le régulateur VEXT (Heltec)
  delay(100);
  pinMode(led_rouge, OUTPUT);
  pinMode(led_verte, OUTPUT);
  digitalWrite(led_rouge, LOW);
  digitalWrite(led_verte, LOW);
  pinMode(OLED_RST, OUTPUT);
  digitalWrite(OLED_RST, LOW);
  delay(20);
  digitalWrite(OLED_RST, HIGH);
  delay(20);
  Wire1.begin(OLED_SDA, OLED_SCL);
  if (!ecran.begin(SSD1306_SWITCHCAPVCC, 0x3C, true, true)) {
    Serial.println("Erreur d'initialisation OLED");
  }
  ecran.clearDisplay();
  ecran.setTextColor(SSD1306_WHITE);
  ecran.setTextSize(1);

  // 2. Initialisation LoRa
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
  int etat = radio.begin(FREQUENCE);
  if (etat != RADIOLIB_ERR_NONE) {
    Serial.println("LoRa erreur " + String(etat));
    ecran.clearDisplay();
    ecran.setCursor(0, 0);
    ecran.println("LoRa Erreur: " + String(etat));
    ecran.display();
    while (true) delay(10);
  }
  radio.setSpreadingFactor(SF);
  radio.setPacketReceivedAction(quandMessageRecu);
  radio.startReceive();

  // 3. WiFi : point d'acces local (serveur web) + connexion au WiFi du broker MQTT
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(WIFI_NOM, WIFI_MDP);
  WiFi.begin(WIFI_STA_NOM, WIFI_STA_MDP);   // non bloquant : la connexion se fait en tache de fond
  serveur.on("/", pageWeb);
  serveur.begin();

  // 4. MQTT
  mqtt.setServer(MQTT_IP, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(2);

  afficherEcran();
}

void loop() {
  serveur.handleClient();
  gererMqtt();

  if (messageRecu) {
    messageRecu = false;

    String message;
    int etat = radio.readData(message);

    if (etat == RADIOLIB_ERR_NONE) {
      Serial.println("Recu : " + message);

      // Format : GROUPE,id,temp,hum,pression,gaz,altitude,proximite,bpm,mq9Ppm,irObjectTemp,hallDeltaMv
      if (morceau(message, 0) == GROUPE) {
        numero      = morceau(message, 1);
        temperature = morceau(message, 2);
        humidite    = morceau(message, 3);
        pression    = morceau(message, 4);
        gaz         = morceau(message, 5);
        altitude    = morceau(message, 6);
        proximite   = morceau(message, 7);
        bpm         = morceau(message, 8);
        CO2_ppm     = morceau(message, 9);
        temp_ir     = morceau(message, 10);
        hall        = morceau(message, 11);
        rssi        = radio.getRSSI();
        dernierMessage = millis();

        evaluerAlertes();   // met aussi a jour les LED
        publierAlerte();    // envoi sur heltec/alerte
        afficherEcran();
      }
    } else {
      Serial.println("Message abime, code " + String(etat));
    }

    radio.startReceive();
  }

  // Changement automatique de page toutes les DUREE_PAGE_MS
  if (millis() - dernierChangementPage >= DUREE_PAGE_MS) {
    dernierChangementPage = millis();
    if (dernierMessage != 0) pageCourante = (pageCourante + 1) % NB_PAGES;
    afficherEcran();
  }

  delay(2);
}