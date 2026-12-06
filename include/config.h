#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// Hardware Pin Definitions (ESP32 NodeMCU 38-Pin)
// ============================================================================
#define DHT_PIN               4       // DHT11 Data Pin
#define DHT_TYPE              DHT11
#define SOIL_PIN              34      // Capacitive Soil Moisture AOUT (ADC1_CH6)
#define RELAY_PIN             26      // 1-Channel Relay IN Pin

// Most 1-channel relay modules are Active-LOW (LOW = ON, HIGH = OFF).
// Set to false if your relay module is Active-HIGH.
#define RELAY_ACTIVE_LOW      true

// ============================================================================
// Soil Moisture Calibration & Watering Thresholds
// ============================================================================
// Adjust these values after measuring your sensor in dry air vs wet soil/water.
#define SOIL_ADC_DRY          3200    // Raw ADC reading when completely dry
#define SOIL_ADC_WET          1400    // Raw ADC reading when completely wet
#define SOIL_SAMPLE_COUNT     5       // Averaging samples to reduce ADC noise

#define DEFAULT_DRY_THRESHOLD 35      // Trigger auto-watering when moisture < 35%

// ============================================================================
// Wi-Fi & Blynk Credentials (Phase 3)
// ============================================================================
#if defined(__has_include)
  #if __has_include("secrets.h")
    #include "secrets.h"
  #endif
#endif

#ifndef BLYNK_TEMPLATE_ID
  #define BLYNK_TEMPLATE_ID   "YOUR_TEMPLATE_ID"
#endif
#ifndef BLYNK_TEMPLATE_NAME
  #define BLYNK_TEMPLATE_NAME "Smart Plant Watering"
#endif
#ifndef BLYNK_AUTH_TOKEN
  #define BLYNK_AUTH_TOKEN    "YOUR_BLYNK_AUTH_TOKEN"
#endif
#ifndef WIFI_SSID
  #define WIFI_SSID           "YOUR_WIFI_SSID"
#endif
#ifndef WIFI_PASS
  #define WIFI_PASS           "YOUR_WIFI_PASSWORD"
#endif

// Blynk Virtual Pins (Datastreams)
#define VPIN_SOIL_MOISTURE    V0      // Integer 0 - 100 (%)
#define VPIN_TEMPERATURE      V1      // Double  0 - 50 (C)
#define VPIN_HUMIDITY         V2      // Double  0 - 100 (%)
#define VPIN_PUMP_SWITCH      V3      // Integer 0 - 1 (Manual Pump Control)
#define VPIN_AUTO_MODE        V4      // Integer 0 - 1 (Auto-Watering Mode)
#define VPIN_POWER_SAVE       V5      // Integer 0 - 1 (Light Sleep Mode)
#define VPIN_DRY_THRESHOLD    V6      // Integer 10 - 80 (Dry Soil Threshold %)

#define DRY_THRESHOLD_MIN     10
#define DRY_THRESHOLD_MAX     80

// ============================================================================
// Timing & Safety Configuration (Milliseconds)
// ============================================================================
#define SENSOR_READ_INTERVAL_MS     2000   // Read sensors every 2 seconds
#define MAX_WATERING_DURATION_MS    8000   // Safety cutoff: max 8s per watering cycle
#define WATERING_COOLDOWN_MS        15000  // Wait 15s after auto-watering before retrying
#define MUTEX_TIMEOUT_MS            200    // Bounded mutex wait to prevent deadlock
#define WIFI_RECONNECT_INTERVAL_MS  10000  // Retry Wi-Fi connection every 10s if dropped
#define BLYNK_RECONNECT_INTERVAL_MS 5000   // Retry Blynk connection every 5s when Wi-Fi is up
#define BLYNK_CONNECT_TIMEOUT_MS    3000   // Non-blocking-friendly Blynk connect timeout
#define POWER_IDLE_TIMEOUT_MS       20000  // Idle time (pump OFF, no activity) before Light Sleep
#define LIGHT_SLEEP_DURATION_SEC    10     // Timer wakeup duration for ESP32 Light Sleep (seconds)
#define POWER_CHECK_INTERVAL_MS     1000   // TaskPowerManager check period
#define NET_PAUSE_TIMEOUT_MS        5000   // Max wait for TaskBlynkWiFi to pause Wi-Fi/Blynk

// ============================================================================
// FreeRTOS Task, Core & Queue Configuration
// ============================================================================
#define CORE_NET                  0      // Core 0: Wi-Fi & Blynk Networking
#define CORE_APP                  1      // Core 1: Sensors, Control & Power

#define TASK_CONTROL_STACK        4096
#define TASK_CONTROL_PRIO         3      // Highest priority: actuator safety control

#define TASK_SENSOR_STACK         4096
#define TASK_SENSOR_PRIO          2

#define TASK_BLYNK_STACK          8192   // Larger stack for Wi-Fi + Blynk TCP client
#define TASK_BLYNK_PRIO           2

#define TASK_POWER_STACK          4096
#define TASK_POWER_PRIO           1      // Lowest priority on Core 1: idle power management

#define SENSOR_QUEUE_LEN          5
#define PUMP_CMD_QUEUE_LEN        10

#endif // CONFIG_H
