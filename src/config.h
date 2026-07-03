/**
 * config.h – Constants i configuració del sistema
 *
 * Defineix pins, intervals, credencials WiFi/MQTT i paràmetres
 * del hardware.  Incloure des de main.cpp amb #include "config.h"
 */

#ifndef CONFIG_H
#define CONFIG_H

// ======================== Pins ========================
#define BUILTIN_RGB_PIN  48   // NeoPixel integrat
#define LDR_PIN           2   // LDR digital (entrada)
#define PWM_PIN          38   // Sortida PWM (per LDR)
#define TOUCH_PIN         5   // Touch capacitiu T5
#define DS18B20_PIN      16   // Bus OneWire del DS18B20
#define POT_PIN           1   // Potenciòmetre (ADC1_CH0)

// ======================== NeoPixel ========================
#define NUM_PIXELS       1

// ======================== LEDs intermitents ========================
#define NUM_LEDS          7

// ======================== Polsadors ========================
#define NUM_BTNS          4

// ======================== PWM (GP38) ========================
#define PWM_FREQ        500
#define PWM_RES           8
#define PWM_DUTY_ON     128
#define PWM_CH            0

// ======================== Antirebot ========================
#define DEBOUNCE_DELAY   50

// ======================== Touch capacitiu ========================
#define TOUCH_THRESHOLD 30000

// ======================== Modes NeoPixel ========================
#define NUM_MODES         4

// ======================== Intervals de mostreig (ms) ========================
#define TEMP_INTERVAL      2000
#define WIFI_CHECK_INTERVAL 10000
#define SENSOR_INTERVAL    1000
#define MQTT_INTERVAL      2000
#define DISPLAY_INTERVAL   1000

// ======================== MQTT (TLS) ========================
#define MQTT_SERVER    "hermes.xaviaicano.duckdns.org"
#define MQTT_PORT      8883

// ======================== WiFi (fallback) ========================
typedef struct {
  const char* ssid;
  const char* password;
  const char* username;   // NULL per PSK, valor per WPA2-Enterprise
} WifiNet;

static const WifiNet wifiNets[] = {
  { "JazzAXA",           "11052006AXA",   NULL },
  { "gencat_ENS_EDU",    "3zfcwj3w3r",    "W08013469" },
  { "gencat_ENS_EDU",    "aqit9e66ee",    "08076637"   },
};
#define NUM_WIFI_NETS (sizeof(wifiNets) / sizeof(wifiNets[0]))

#endif // CONFIG_H
