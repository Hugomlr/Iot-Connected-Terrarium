# Iot Connected Terrarium
A Connected Terrarium for our Turtle Gertrude
# Station Météo & Télémétrie IoT — ESP32 Heltec LoRa V3

Ce projet permet de collecter les données de plusieurs capteurs (température, humidité, pression, gaz BME680, luminosité TMG3993, gaz CO MQ-9, effet Hall, température infrarouge MLX90614) sur une carte **ESP32 Heltec WiFi LoRa 32 (V3)**, de les afficher sur l'écran OLED intégré, et de les transmettre simultanément via **LoRa** (vers un récepteur) et **MQTT** (vers une interface web HTML via WebSocket).

---

## 1. Architecture et Matériel

* **Carte principale (Émetteur) :** Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)
* **Carte réceptrice :** Seconde carte Heltec LoRa 32 V3 configurée sur la fréquence `868.1 MHz` (SF `7`)
* **Brochage des capteurs :**
  * **Bus I2C (`Wire1`) :** SDA = `GPIO 42`, SCL = `GPIO 41` (BME680 `0x76/0x77`, TMG3993 `0x39`, MLX90614 `0x5A`)
  * **MQ-9 (Gaz CO) :** `GPIO 2` (entrée analogique avec pont diviseur `1.5`)
  * **Capteur à effet Hall :** `GPIO 3` (entrée analogique)
  * **LED blanche (pilotable à distance) :** `GPIO 4`
  * **Écran OLED :** SDA = `GPIO 17`, SCL = `GPIO 18`, RST = `GPIO 21`
  * **Module LoRa SX1262 :** NSS = `8`, SCK = `9`, MOSI = `10`, MISO = `11`, RST = `12`, BUSY = `13`, DIO1 = `14`

---

## 2. Configurer le Wi-Fi et l'adresse du Broker MQTT

Avant de téléverser le code dans l'ESP32, ouvrez le fichier `.ino` dans l'IDE Arduino et modifiez les paramètres réseau selon votre point d'accès (partage de connexion ou routeur) :

```cpp
// WIFI
const char* ssid = "OnePlus 13";      // Remplacer par le nom de votre réseau Wi-Fi
const char* password = "Telemetrie";  // Remplacer par le mot de passe du Wi-Fi

// MQTT
const char* mqtt_server = "10.71.98.12"; // Remplacer par l'IP locale du PC hébergeant le broker MQTT
const int mqtt_port = 1883;