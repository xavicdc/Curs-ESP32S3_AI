/**
 * Exercici1_Blink – ESP32-S3 Multi-Sensor & Control System
 *
 * Plataforma de control amb múltiples sensors i actuadors:
 *   - DS18B20 (temperatura) via OneWire, pin GP16
 *   - LDR (llum) digital, pin GP2
 *   - Potenciòmetre analògic, pin GP1
 *   - Touch capacitiu, pin GP5
 *   - 4 polsadors a terra (GP39-42) que commuten 4 LEDs (GP7,15,47,21)
 *   - 3 LEDs addicionals intermitents independents (GP6,18,17)
 *   - LED RGB (NeoPixel WS2812) integrat al GPIO48
 *   - PWM 500Hz al GP38 (activat per LDR)
 *   - Pantalla GC9A01 (240x240 rodona, SPI: GP10-14)
 *   - WiFi (JazzAXA) + MQTT sobre TLS (hermes.xaviaicano.duckdns.org:8883)
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <Adafruit_NeoPixel.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <TFT_eSPI.h>

// ---- Pins ----
#define BUILTIN_RGB_PIN  48   // NeoPixel integrat
#define LDR_PIN           2   // LDR digital (entrada)
#define PWM_PIN          38   // Sortida PWM (per LDR)
#define TOUCH_PIN         5   // Touch capacitiu T5
#define DS18B20_PIN      16   // Bus OneWire del DS18B20
#define POT_PIN           1   // Potenciòmetre (ADC1_CH0)

// ---- Configuració LED RGB (NeoPixel) ----
#define NUM_PIXELS       1

// ---- Configuració LEDs intermitents ----
#define NUM_LEDS          7   // Total LEDs control·lats per temps

// ---- Configuració polsadors ----
#define NUM_BTNS          4

// ---- PWM del GP38 (controlat per LDR) ----
#define PWM_FREQ        500   // Freqüència del PWM (Hz)
#define PWM_RES           8   // Resolució (bits)
#define PWM_DUTY_ON     128   // Duty cycle al 50%
#define PWM_CH            0   // Canal LEDC

// ---- Antirebot polsadors ----
#define DEBOUNCE_DELAY   50   // (ms)

// ---- Llindar touch capacitiu ----
#define TOUCH_THRESHOLD 30000 // Valor per sota del qual es detecta pressió

// ---- Modes del NeoPixel ----
#define NUM_MODES         4

// ---- Intervals de mostreig i comunicació (ms) ----
#define TEMP_INTERVAL   2000  // Temperatura
#define WIFI_CHECK_INTERVAL 10000 // Estat WiFi
#define SENSOR_INTERVAL 1000  // Touch + potenciòmetre
#define MQTT_INTERVAL  2000  // Reconnexió MQTT
#define DISPLAY_INTERVAL 1000 // Actualització pantalla

// ---- MQTT (TLS) ----
#define MQTT_SERVER    "hermes.xaviaicano.duckdns.org"
#define MQTT_PORT      8883

// ---- WiFi (múltiples xarxes amb fallback) ----
typedef struct {
  const char* ssid;
  const char* password;
  const char* username;   // NULL per PSK, valor per WPA2-Enterprise
} WifiNet;

static const WifiNet wifiNets[] = {
  // 1a opció: xarxa domèstica PSK
  { "JazzAXA",           "11052006AXA",   NULL },
  // 2a opció: WPA2-Enterprise (gencat) amb primer usuari
  { "gencat_ENS_EDU",    "3zfcwj3w3r",    "W08013469" },
  // 3a opció: WPA2-Enterprise amb segon usuari
  { "gencat_ENS_EDU",    "aqit9e66ee",    "08076637"   },
};
#define NUM_WIFI_NETS (sizeof(wifiNets) / sizeof(wifiNets[0]))

// ---- Instàncies globals ----
Adafruit_NeoPixel rgb(NUM_PIXELS, BUILTIN_RGB_PIN, NEO_GRB + NEO_KHZ800);
OneWire oneWire(DS18B20_PIN);
DallasTemperature sensors(&oneWire);
WiFiClientSecure espClient;       // Client TLS per MQTT
PubSubClient mqtt(espClient);      // Client MQTT
TFT_eSPI tft;                      // Pantalla GC9A01

/**
 * Estructura d'un LED intermitent.
 * Cada LED té un pin, un interval de commutació,
 * un temporitzador intern, l'estat actual i si està habilitat.
 */
struct Led {
  uint8_t pin;              // GPIO de sortida
  unsigned long interval;   // Període de commutació (ms)
  unsigned long previous;   // Últim canvi (ms)
  bool state;               // Estat actual (HIGH/LOW)
  bool enabled;             // Habilitat/deshabilitat per polsador
};

// Taula de LEDs amb intervals distribuïts entre 500ms i 2000ms
Led leds[NUM_LEDS] = {
  { 7,    600, 0, false, true },
  { 15,   850, 0, false, true },
  { 47,  1100, 0, false, true },
  { 21,  1300, 0, false, true },
  { 6,   1700, 0, false, true },
  { 18,  2000, 0, false, true },
  { 17,   500, 0, false, true },
};

/**
 * Estructura d'un polsador a terra (INPUT_PULLUP).
 * En detectar flanc de baixada commuta l'estat "enabled"
 * del LED corresponent (ledIndex).
 */
struct Button {
  uint8_t pin;              // GPIO d'entrada
  uint8_t ledIndex;         // Índex a l'array leds[]
  bool lastState;           // Última lectura per detectar flanc
  unsigned long debounceTime; // Temporitzador antirebot
};

Button btns[NUM_BTNS] = {
  { 39, 0, HIGH, 0 },  // GP39 → GP7
  { 40, 1, HIGH, 0 },  // GP40 → GP15
  { 41, 2, HIGH, 0 },  // GP41 → GP47
  { 42, 3, HIGH, 0 },  // GP42 → GP21
};

// ---- Variables globals de control ----
unsigned long rgbPrevious = 0;     // Temporitzador NeoPixel
const long rgbInterval = 100;      // Període base NeoPixel (ms)
int hue = 0;                       // Matís HSV actual
int mode = 0;                      // Mode de seqüència NeoPixel (0..NUM_MODES-1)
bool lastTouch = false;            // Estat anterior del touch per flanc
unsigned long tempPrevious = 0;    // Temporitzador temperatura
unsigned long wifiPrevious = 0;    // Temporitzador comprovació WiFi
unsigned long sensorPrevious = 0;  // Temporitzador sensors (touch+pot)
unsigned long mqttPrevious = 0;    // Temporitzador reconnexió MQTT
unsigned long displayPrevious = 0; // Temporitzador actualització pantalla
bool lastLdrState = false;         // Estat anterior del LDR per flanc
float temperatureCache = 0;        // Última temperatura llegida (°C)
int lastTouchVal = 0;              // Últim valor cru del touch
int lastPotVal = 0;                // Últim valor del potenciòmetre (ADC)

/**
 * setup() – Inicialització del sistema.
 *
 *  1. Pantalla GC9A01:  demo gràfica inicial
 *  2. WiFi:              connexió amb fallback: JazzAXA (PSK) →
 *                        gencat_ENS_EDU (WPA2-Enterprise, 2 usuaris)
 *  3. MQTT/TLS:          client insegur (certificat no verificat)
 *  4. GPIOs:             LDR, polsadors, LEDs, PWM, bus OneWire
 *  5. NeoPixel:          engegat amb brillo 50
 */
void setup() {
  Serial.begin(115200);
  Serial.println();

  // ---------- Demo inicial a la pantalla ----------
  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.setTextSize(2);
  tft.drawCentreString("Exercici1", 120, 20, 2);
  tft.setTextSize(1);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.drawCentreString("GC9A01 Demo", 120, 50, 2);
  tft.fillRect(60, 80, 120, 80, TFT_BLUE);
  tft.fillCircle(120, 120, 30, TFT_RED);
  tft.drawRoundRect(10, 10, 220, 220, 20, TFT_GREEN);

  // ---------- WiFi (fallback entre múltiples xarxes) ----------
  // Per cada xarxa de la llista fa un intent de connexió.
  // Per PSK usa WiFi.begin(ssid, pwd).
  // Per WPA2-Enterprise usa WiFi.begin(ssid, WPA2_AUTH_PEAP, user, user, pwd).
  tft.setTextColor(TFT_YELLOW, TFT_BLACK);
  tft.drawCentreString("Connectant WiFi...", 120, 180, 2);
  Serial.println("--- WiFi scan ---");

  bool wifiOk = false;
  for (unsigned int n = 0; n < NUM_WIFI_NETS && !wifiOk; n++) {
    Serial.print("Provant "); Serial.println(wifiNets[n].ssid);
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.drawCentreString(wifiNets[n].ssid, 120, 200, 1);

    if (wifiNets[n].username != NULL) {
      // WPA2-Enterprise
      WiFi.begin(wifiNets[n].ssid, WPA2_AUTH_PEAP,
                 wifiNets[n].username, wifiNets[n].username,
                 wifiNets[n].password);
    } else {
      // PSK
      WiFi.begin(wifiNets[n].ssid, wifiNets[n].password);
    }

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
      delay(500);
      Serial.print(".");
      attempts++;
    }
    if (WiFi.status() == WL_CONNECTED) {
      wifiOk = true;
      Serial.println();
      Serial.print("  Connectat! IP: ");
      Serial.println(WiFi.localIP());
      tft.setTextColor(TFT_GREEN, TFT_BLACK);
      tft.drawCentreString("WiFi OK", 120, 215, 2);
      tft.setTextColor(TFT_WHITE, TFT_BLACK);
      char ipBuf[16];
      IPAddress ip = WiFi.localIP();
      snprintf(ipBuf, sizeof(ipBuf), "%d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
      tft.drawCentreString(ipBuf, 120, 228, 1);
    } else {
      Serial.println("  no trobada");
    }
  }
  if (!wifiOk) {
    Serial.println("Error: cap xarxa disponible");
    tft.drawCentreString("WiFi FAIL", 120, 215, 2);
  }

  // ---------- MQTT (TLS sense autenticació) ----------
  espClient.setInsecure();               // No valida el certificat del servidor
  mqtt.setServer(MQTT_SERVER, MQTT_PORT);

  // ---------- GPIOs ----------
  pinMode(LDR_PIN, INPUT);               // LDR digital

  for (int i = 0; i < NUM_BTNS; i++) {   // Polsadors a terra
    pinMode(btns[i].pin, INPUT_PULLUP);
  }

  rgb.begin();                            // NeoPixel
  rgb.setBrightness(50);
  rgb.show();

  for (int i = 0; i < NUM_LEDS; i++) {    // LEDs de sortida
    pinMode(leds[i].pin, OUTPUT);
    digitalWrite(leds[i].pin, LOW);
  }

  ledcSetup(PWM_CH, PWM_FREQ, PWM_RES);  // PWM per GP38
  ledcAttachPin(PWM_PIN, PWM_CH);
  ledcWrite(PWM_CH, 0);

  sensors.begin();                        // DS18B20
}

/**
 * mqttReconnect() – Reintenta la connexió al broker MQTT.
 *
 * Es crida periòdicament des del loop(). No fa res si el client
 * ja està connectat o si el WiFi no està actiu.
 */
void mqttReconnect() {
  if (!mqtt.connected() && WiFi.status() == WL_CONNECTED) {
    Serial.print("MQTT reconnectant...");
    if (mqtt.connect("ESP32S3_Exercici1")) {
      Serial.println(" connectat!");
    } else {
      Serial.print(" fallida, rc=");
      Serial.println(mqtt.state());
    }
  }
}

/**
 * mqttPublish() – Publica un missatge MQTT només si el client
 * està connectat. Els topics segueixen l'estructura exercici1/...
 */
void mqttPublish(const char* topic, const char* payload) {
  if (mqtt.connected()) {
    mqtt.publish(topic, payload);
  }
}

/**
 * loop() – Cicle principal del sistema.
 *
 * Executa en cada iteració:
 *  – Manteniment MQTT (loop + reconnexió periòdica)
 *  – Lectura del LDR amb detecció de flanc i activació PWM
 *  – Detecció de pulsacions (flanc de baixada amb antirebot)
 *    i commutació dels LEDs corresponents
 *  – Commutació autònoma dels LEDs intermitents
 *  – Detecció de touch capacitatiu (flanc) i publicació MQTT
 *  – Comprovació periòdica de l'estat WiFi
 *  – Lectura periòdica de touch raw + potenciòmetre
 *  – Lectura periòdica del DS18B20
 *  – Actualització del NeoPixel (ràpid si tocat, normal si no)
 *  – Actualització de la pantalla GC9A01 amb totes les dades
 */
void loop() {
  unsigned long now = millis();

  // ========== MQTT ==========
  mqtt.loop();
  if (now - mqttPrevious >= MQTT_INTERVAL) {
    mqttPrevious = now;
    mqttReconnect();
  }

  // ========== LDR → PWM ==========
  // Quan el LDR està tapat (LOW) activa el PWM al GP38
  bool ldrCovered = digitalRead(LDR_PIN) == LOW;
  if (ldrCovered != lastLdrState) {
    lastLdrState = ldrCovered;
    Serial.print("LDR ");
    Serial.println(ldrCovered ? "tapat" : "destapat");
    mqttPublish("exercici1/ldr", ldrCovered ? "tapat" : "destapat");
  }
  ledcWrite(PWM_CH, ldrCovered ? PWM_DUTY_ON : 0);

  // ========== Polsadors → LEDs ==========
  // Flanc de baixada (HIGH→LOW) amb antirebot commuta l'estat
  // del LED corresponent
  for (int i = 0; i < NUM_BTNS; i++) {
    bool read = digitalRead(btns[i].pin);
    if (read == LOW && btns[i].lastState == HIGH && now - btns[i].debounceTime > DEBOUNCE_DELAY) {
      btns[i].debounceTime = now;
      leds[btns[i].ledIndex].enabled = !leds[btns[i].ledIndex].enabled;
      Serial.print("GP");
      Serial.print(btns[i].pin);
      Serial.print(" -> GP");
      Serial.print(leds[btns[i].ledIndex].pin);
      Serial.println(leds[btns[i].ledIndex].enabled ? " ON" : " OFF");
      char topic[32], payload[8];
      snprintf(topic, sizeof(topic), "exercici1/gp%d", leds[btns[i].ledIndex].pin);
      snprintf(payload, sizeof(payload), "%s", leds[btns[i].ledIndex].enabled ? "ON" : "OFF");
      mqttPublish(topic, payload);
      if (!leds[btns[i].ledIndex].enabled) {
        digitalWrite(leds[btns[i].ledIndex].pin, LOW);
      }
    }
    btns[i].lastState = read;
  }

  // ========== LEDs intermitents ==========
  // Cada LED commuta independentment segons el seu interval
  for (int i = 0; i < NUM_LEDS; i++) {
    if (!leds[i].enabled) continue;
    if (now - leds[i].previous >= leds[i].interval) {
      leds[i].previous = now;
      leds[i].state = !leds[i].state;
      digitalWrite(leds[i].pin, leds[i].state);
    }
  }

  // ========== Touch capacitiu (flanc) ==========
  bool touch = touchRead(TOUCH_PIN) < TOUCH_THRESHOLD;
  if (touch && !lastTouch) {
    Serial.println("Touch: pressionat");
    mqttPublish("exercici1/touch", "pressionat");
  }
  if (!touch && lastTouch) {
    Serial.println("Touch: alliberat");
    mqttPublish("exercici1/touch", "alliberat");
  }
  lastTouch = touch;

  // ========== Comprovació WiFi ==========
  if (now - wifiPrevious >= WIFI_CHECK_INTERVAL) {
    wifiPrevious = now;
    if (WiFi.status() == WL_CONNECTED) {
      Serial.print("WiFi connectat. IP: ");
      Serial.println(WiFi.localIP());
    } else {
      Serial.println("WiFi desconnectat!");
    }
  }

  // ========== Sensors periòdics (touch raw + pot) ==========
  if (now - sensorPrevious >= SENSOR_INTERVAL) {
    sensorPrevious = now;
    lastTouchVal = touchRead(TOUCH_PIN);
    lastPotVal = analogRead(POT_PIN);
    float potVolt = (lastPotVal / 4095.0) * 3.3;
    Serial.print("Touch raw: ");
    Serial.print(lastTouchVal);
    Serial.print(" | Pot: ");
    Serial.print(lastPotVal);
    Serial.print(" (");
    Serial.print(potVolt, 2);
    Serial.println(" V)");
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", lastTouchVal);
    mqttPublish("exercici1/touch_raw", buf);
    snprintf(buf, sizeof(buf), "%d", lastPotVal);
    mqttPublish("exercici1/pot", buf);
    snprintf(buf, sizeof(buf), "%.2f", potVolt);
    mqttPublish("exercici1/pot_voltage", buf);
  }

  // ========== Temperatura DS18B20 ==========
  if (now - tempPrevious >= TEMP_INTERVAL) {
    tempPrevious = now;
    sensors.requestTemperatures();
    temperatureCache = sensors.getTempCByIndex(0);
    Serial.print("Temperatura: ");
    Serial.print(temperatureCache);
    Serial.println(" °C");
    char buf[16];
    snprintf(buf, sizeof(buf), "%.2f", temperatureCache);
    mqttPublish("exercici1/temperatura", buf);
  }

  // ========== NeoPixel (LED RGB) ==========
  // Si el touch està actiu: canvi ràpid de color (10×)
  // Si no: seqüència normal segons el mode seleccionat
  if (now - rgbPrevious >= rgbInterval) {
    rgbPrevious = now;
    uint32_t color;
    if (touch) {
      color = rgb.ColorHSV(hue, 255, 255);
      hue += 51200;                     // Ràpid (10×)
    } else {
      switch (mode) {
        case 0: color = rgb.ColorHSV(hue, 255, 255);            hue += 5120;  break;
        case 1: color = rgb.ColorHSV(hue, 200, 255);            hue += 1024;  break;
        case 2: color = rgb.ColorHSV(30000 + hue % 10000, 255, 255); hue += 512; break;
        case 3: color = rgb.ColorHSV(0, 0, 255);                         break;
      }
    }
    rgb.setBrightness(50);
    rgb.setPixelColor(0, color);
    rgb.show();
  }

  // ========== Pantalla GC9A01 (rodona 240×240) ==========
  // Dades dibuixades centrades amb font gran (2) per ocupar ~80% del cercle.
  if (now - displayPrevious >= DISPLAY_INTERVAL) {
    displayPrevious = now;
    tft.fillScreen(TFT_BLACK);

    int touchVal = touchRead(TOUCH_PIN);
    int potVal = analogRead(POT_PIN);
    float potVolt = (potVal / 4095.0) * 3.3;

    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);

    // ---- Marc circular (triple línia) ----
    tft.drawCircle(120, 120, 117, TFT_DARKGREY);
    tft.drawCircle(120, 120, 118, TFT_DARKGREY);

    // ---- Títol (font 4, 26px) ----
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.drawString("Exercici1", 120, 20, 4);

    // ---- Línies de dades (font 2, ~16px) ----
    #define Y2 44
    #define S2 20
    char buf[48];
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    snprintf(buf, sizeof(buf), "Temp: %.1fC", temperatureCache);
    tft.drawString(buf, 120, Y2 + S2 * 0, 2);
    snprintf(buf, sizeof(buf), "WiFi: %s", WiFi.status() == WL_CONNECTED ? "OK" : "NO");
    tft.drawString(buf, 120, Y2 + S2 * 1, 2);
    snprintf(buf, sizeof(buf), "LDR: %s", ldrCovered ? "TAPAT" : "LLIURE");
    tft.drawString(buf, 120, Y2 + S2 * 2, 2);
    snprintf(buf, sizeof(buf), "MQTT: %s", mqtt.connected() ? "OK" : "NO");
    tft.drawString(buf, 120, Y2 + S2 * 3, 2);

    // ---- Touch+Pot en una línia (font 2) ----
    snprintf(buf, sizeof(buf), "Touch:%d %s", touchVal, touch ? "PULS" : "---");
    tft.setTextColor(touch ? TFT_GREEN : TFT_WHITE, TFT_BLACK);
    tft.drawString(buf, 120, Y2 + S2 * 4, 2);
    snprintf(buf, sizeof(buf), "Pot:%d %.2fV", potVal, potVolt);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(buf, 120, Y2 + S2 * 5, 2);

    // ---- Polsadors / LEDs (dues columnes, font 2) ----
    #define YT 168
    for (int i = 0; i < 2; i++) {
      int y = YT + i * 20;
      int b1 = i * 2, b2 = i * 2 + 1;
      bool s1 = digitalRead(btns[b1].pin) == LOW;
      bool s2 = digitalRead(btns[b2].pin) == LOW;
      bool e1 = leds[btns[b1].ledIndex].enabled;
      bool e2 = leds[btns[b2].ledIndex].enabled;

      tft.setTextColor(s1 ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
      snprintf(buf, sizeof(buf), "GP%d.%s", btns[b1].pin, s1 ? "P" : ".");
      tft.drawString(buf, 45, y, 2);
      tft.setTextColor(e1 ? TFT_GREEN : TFT_RED, TFT_BLACK);
      snprintf(buf, sizeof(buf), "GP%d %s", leds[btns[b1].ledIndex].pin, e1 ? "ON" : "OF");
      tft.drawString(buf, 110, y, 2);

      tft.setTextColor(s2 ? TFT_GREEN : TFT_DARKGREY, TFT_BLACK);
      snprintf(buf, sizeof(buf), "GP%d.%s", btns[b2].pin, s2 ? "P" : ".");
      tft.drawString(buf, 155, y, 2);
      tft.setTextColor(e2 ? TFT_GREEN : TFT_RED, TFT_BLACK);
      snprintf(buf, sizeof(buf), "GP%d %s", leds[btns[b2].ledIndex].pin, e2 ? "ON" : "OF");
      tft.drawString(buf, 195, y, 2);
    }
  }
}
