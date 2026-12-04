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
// Timing & Safety Configuration (Milliseconds)
// ============================================================================
#define SENSOR_READ_INTERVAL_MS   2000   // Read sensors every 2 seconds
#define MAX_WATERING_DURATION_MS  8000   // Safety cutoff: max 8s per watering cycle
#define WATERING_COOLDOWN_MS      15000  // Wait 15s after auto-watering before retrying
#define MUTEX_TIMEOUT_MS          200    // Bounded mutex wait to prevent deadlock

// ============================================================================
// FreeRTOS Task, Core & Queue Configuration
// ============================================================================
#define CORE_NET                  0      // Core 0: Networking / Telemetry (Blynk in Phase 3)
#define CORE_APP                  1      // Core 1: Sensors, Control & Power

#define TASK_CONTROL_STACK        4096
#define TASK_CONTROL_PRIO         3      // Highest priority: actuator safety control

#define TASK_SENSOR_STACK         4096
#define TASK_SENSOR_PRIO          2

#define TASK_TELEMETRY_STACK      4096
#define TASK_TELEMETRY_PRIO       1

#define SENSOR_QUEUE_LEN          5
#define PUMP_CMD_QUEUE_LEN        10

#endif // CONFIG_H
