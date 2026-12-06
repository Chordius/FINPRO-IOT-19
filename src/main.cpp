#include <Arduino.h>
#include <DHT.h>
#include <stdarg.h>
#include <string.h>

#include "config.h"
#include "system_types.h"

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>

// ============================================================================
// Peripherals
// ============================================================================
DHT dht(DHT_PIN, DHT_TYPE);

// ============================================================================
// FreeRTOS Handles (Modules 1 - 5, 7, 9)
// ============================================================================
static QueueHandle_t sensorQueue = nullptr;
static QueueHandle_t pumpCmdQueue = nullptr;
static SemaphoreHandle_t stateMutex = nullptr;
static SemaphoreHandle_t serialMutex = nullptr;
static TimerHandle_t wateringSafetyTimer = nullptr;

static TaskHandle_t taskSensorHandle = nullptr;
static TaskHandle_t taskControlHandle = nullptr;
static TaskHandle_t taskBlynkHandle = nullptr;

// Shared state (MUST only be accessed while holding stateMutex)
static SystemState systemState = {
  .pumpOn = false,
  .autoMode = true,
  .sleepEnabled = false,
  .dryThreshold = DEFAULT_DRY_THRESHOLD,
  .lastWateringStopMs = 0,
  .latestSensor = {0, 0, 0.0f, 0.0f, false, 0}
};

// Tracked exclusively inside TaskBlynkWiFi (Core 0) to sync local state -> Blynk
static volatile bool syncPumpPending = false;
static volatile bool syncAutoPending = false;
static bool lastSyncedPumpOn = false;
static bool lastSyncedAutoMode = true;

// ============================================================================
// Helper Functions
// ============================================================================
static void safeLogf(const char *fmt, ...) {
  char buf[224];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  if (serialMutex != nullptr &&
      xSemaphoreTake(serialMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
    Serial.print(buf);
    xSemaphoreGive(serialMutex);
  }
}

static void setRelayHardware(bool turnOn) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(RELAY_PIN, turnOn ? LOW : HIGH);
  } else {
    digitalWrite(RELAY_PIN, turnOn ? HIGH : LOW);
  }
}

static int readSoilAdcAveraged() {
  long sum = 0;
  for (int i = 0; i < SOIL_SAMPLE_COUNT; i++) {
    sum += analogRead(SOIL_PIN);
  }
  return static_cast<int>(sum / SOIL_SAMPLE_COUNT);
}

static int mapSoilPercent(int rawAdc) {
  // Capacitive sensors usually output higher ADC when dry, lower when wet
  int pct = map(rawAdc, SOIL_ADC_DRY, SOIL_ADC_WET, 0, 100);
  return constrain(pct, 0, 100);
}

static bool sendPumpCommand(PumpCommandType cmdType, TickType_t waitTicks = 0) {
  if (pumpCmdQueue == nullptr) {
    return false;
  }
  PumpCommand cmd = {.type = cmdType};
  return xQueueSend(pumpCmdQueue, &cmd, waitTicks) == pdTRUE;
}

static bool hasWifiCredentials() {
  return (strlen(WIFI_SSID) > 0) && (strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0);
}

static bool hasBlynkCredentials() {
  return (strlen(BLYNK_AUTH_TOKEN) > 0) &&
         (strcmp(BLYNK_AUTH_TOKEN, "YOUR_BLYNK_AUTH_TOKEN") != 0) &&
         (strlen(BLYNK_TEMPLATE_ID) > 0) &&
         (strcmp(BLYNK_TEMPLATE_ID, "YOUR_TEMPLATE_ID") != 0);
}

// ============================================================================
// Module 5: Software Timer Callback (Max Watering Duration Safety Cutoff)
// ============================================================================
static void onWateringSafetyTimeout(TimerHandle_t xTimer) {
  (void)xTimer;
  // Never block inside a FreeRTOS timer callback; push timeout command to queue.
  sendPumpCommand(CMD_SAFETY_TIMEOUT, 0);
}

// ============================================================================
// Module 9: Blynk IoT Callbacks (Executed inside Blynk.run() on Core 0)
// ============================================================================
BLYNK_CONNECTED() {
  bool pumpOn = false;
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
    pumpOn = systemState.pumpOn;
    xSemaphoreGive(stateMutex);
  }

  // Push actual hardware pump state so dashboard switch never drifts out of sync
  Blynk.virtualWrite(VPIN_PUMP_SWITCH, pumpOn ? 1 : 0);
  lastSyncedPumpOn = pumpOn;
  syncPumpPending = false;

  // Pull user-configured switches/sliders from Blynk Cloud if previously set
  Blynk.syncVirtual(VPIN_AUTO_MODE, VPIN_POWER_SAVE, VPIN_DRY_THRESHOLD);
  safeLogf("[Blynk] Connected to Blynk Cloud! Synced initial state.\n");
}

BLYNK_WRITE(VPIN_PUMP_SWITCH) {
  int val = param.asInt();
  safeLogf("[Blynk] V3 Pump Switch -> %s\n", val ? "ON" : "OFF");
  sendPumpCommand(val != 0 ? CMD_MANUAL_START : CMD_MANUAL_STOP, pdMS_TO_TICKS(50));
}

BLYNK_WRITE(VPIN_AUTO_MODE) {
  bool newAuto = (param.asInt() != 0);
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
    systemState.autoMode = newAuto;
    xSemaphoreGive(stateMutex);
  }
  lastSyncedAutoMode = newAuto;
  syncAutoPending = false;
  safeLogf("[Blynk] V4 Auto Mode -> %s\n", newAuto ? "ON" : "OFF");
}

BLYNK_WRITE(VPIN_POWER_SAVE) {
  bool newSleep = (param.asInt() != 0);
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
    systemState.sleepEnabled = newSleep;
    xSemaphoreGive(stateMutex);
  }
  safeLogf("[Blynk] V5 Power-Save -> %s\n", newSleep ? "ON" : "OFF");
}

BLYNK_WRITE(VPIN_DRY_THRESHOLD) {
  int newThreshold = constrain(param.asInt(), DRY_THRESHOLD_MIN, DRY_THRESHOLD_MAX);
  if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
    systemState.dryThreshold = newThreshold;
    xSemaphoreGive(stateMutex);
  }
  safeLogf("[Blynk] V6 Dry Threshold -> %d%%\n", newThreshold);
}

// ============================================================================
// Task 1: Sensor Reading (Core 1, Priority 2)
// ============================================================================
static void TaskSensorRead(void *pvParameters) {
  (void)pvParameters;
  TickType_t lastWakeTime = xTaskGetTickCount();
  const TickType_t intervalTicks = pdMS_TO_TICKS(SENSOR_READ_INTERVAL_MS);

  for (;;) {
    int soilRaw = readSoilAdcAveraged();
    int soilPct = mapSoilPercent(soilRaw);

    float tempC = dht.readTemperature();
    float hum = dht.readHumidity();
    bool dhtOk = !(isnan(tempC) || isnan(hum));

    SensorData sample = {
      .soilRaw = soilRaw,
      .soilPercent = soilPct,
      .temperatureC = dhtOk ? tempC : -1.0f,
      .humidity = dhtOk ? hum : -1.0f,
      .dhtValid = dhtOk,
      .timestampMs = millis()
    };

    bool shouldAutoWater = false;

    // Update shared state & evaluate auto-watering under stateMutex
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
      systemState.latestSensor = sample;

      uint32_t nowMs = millis();
      bool cooldownDone = (systemState.lastWateringStopMs == 0) ||
                          ((nowMs - systemState.lastWateringStopMs) >= WATERING_COOLDOWN_MS);

      if (systemState.autoMode &&
          !systemState.pumpOn &&
          cooldownDone &&
          (sample.soilPercent < systemState.dryThreshold)) {
        shouldAutoWater = true;
      }

      xSemaphoreGive(stateMutex);
    }

    // Publish sensor snapshot to telemetry queue (non-blocking)
    if (xQueueSend(sensorQueue, &sample, 0) != pdTRUE) {
      // Queue full: drop oldest item and enqueue newest sample
      SensorData dropped;
      xQueueReceive(sensorQueue, &dropped, 0);
      xQueueSend(sensorQueue, &sample, 0);
    }

    if (shouldAutoWater) {
      safeLogf("[Sensor] Soil dry (%d%%). Requesting AUTO_START.\n", sample.soilPercent);
      sendPumpCommand(CMD_AUTO_START, pdMS_TO_TICKS(50));
    }

    vTaskDelayUntil(&lastWakeTime, intervalTicks);
  }
}

// ============================================================================
// Task 2: Watering & Safety Control (Core 1, Priority 3)
// ============================================================================
static void TaskWateringControl(void *pvParameters) {
  (void)pvParameters;
  PumpCommand cmd;

  for (;;) {
    if (xQueueReceive(pumpCmdQueue, &cmd, portMAX_DELAY) != pdTRUE) {
      continue;
    }

    bool changed = false;
    bool newPumpState = false;
    const char *reason = "";

    // Keep stateMutex critical section short and never call safeLogf while holding it
    if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
      switch (cmd.type) {
        case CMD_AUTO_START:
          if (systemState.autoMode && !systemState.pumpOn) {
            systemState.pumpOn = true;
            setRelayHardware(true);
            xTimerReset(wateringSafetyTimer, 0);
            changed = true;
            newPumpState = true;
            reason = "AUTO_START";
          }
          break;

        case CMD_MANUAL_START:
          if (!systemState.pumpOn) {
            systemState.pumpOn = true;
            setRelayHardware(true);
            xTimerReset(wateringSafetyTimer, 0);
            changed = true;
            newPumpState = true;
            reason = "MANUAL_START";
          }
          break;

        case CMD_MANUAL_STOP:
          if (systemState.pumpOn) {
            systemState.pumpOn = false;
            systemState.lastWateringStopMs = millis();
            setRelayHardware(false);
            xTimerStop(wateringSafetyTimer, 0);
            changed = true;
            newPumpState = false;
            reason = "MANUAL_STOP";
          }
          break;

        case CMD_SAFETY_TIMEOUT:
          if (systemState.pumpOn) {
            systemState.pumpOn = false;
            systemState.lastWateringStopMs = millis();
            setRelayHardware(false);
            changed = true;
            newPumpState = false;
            reason = "SAFETY_TIMEOUT (Max duration reached)";
          }
          break;
      }

      xSemaphoreGive(stateMutex);
    }

    if (changed) {
      syncPumpPending = true;
      safeLogf("[Control] Pump %s | Reason: %s\n",
               newPumpState ? "ON" : "OFF",
               reason);
    }
  }
}

// ============================================================================
// Task 3: Wi-Fi, Blynk IoT Telemetry & Serial Handler (Core 0, Priority 2)
// ============================================================================
static void TaskBlynkWiFi(void *pvParameters) {
  (void)pvParameters;
  SensorData data;

  const bool wifiConfigured = hasWifiCredentials();
  const bool blynkConfigured = hasBlynkCredentials();

  bool wifiWasConnected = false;
  bool blynkWasConnected = false;
  bool blynkConfiguredClient = false;
  uint32_t lastWifiAttemptMs = 0;
  uint32_t lastBlynkAttemptMs = 0;

  if (!wifiConfigured) {
    safeLogf("[WiFi] Credentials not configured (copy include/secrets.example.h -> include/secrets.h). Running offline.\n");
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    lastWifiAttemptMs = millis();
    safeLogf("[WiFi] Connecting to SSID '%s' on Core %d...\n", WIFI_SSID, xPortGetCoreID());

    if (blynkConfigured) {
      Blynk.config(BLYNK_AUTH_TOKEN);
      blynkConfiguredClient = true;
    } else {
      safeLogf("[Blynk] Auth token / Template ID not configured. Blynk disabled.\n");
    }
  }

  for (;;) {
    uint32_t nowMs = millis();

    // 1. Manage Wi-Fi connection & automatic reconnect (Module 7)
    if (wifiConfigured) {
      bool wifiConnected = (WiFi.status() == WL_CONNECTED);

      if (wifiConnected && !wifiWasConnected) {
        safeLogf("[WiFi] Connected! IP: %s | RSSI: %d dBm\n",
                 WiFi.localIP().toString().c_str(),
                 WiFi.RSSI());
      } else if (!wifiConnected && wifiWasConnected) {
        safeLogf("[WiFi] Disconnected! Scheduling reconnect...\n");
      }
      wifiWasConnected = wifiConnected;

      if (!wifiConnected && (nowMs - lastWifiAttemptMs >= WIFI_RECONNECT_INTERVAL_MS)) {
        lastWifiAttemptMs = nowMs;
        safeLogf("[WiFi] Reconnecting to '%s'...\n", WIFI_SSID);
        WiFi.disconnect(false);
        WiFi.begin(WIFI_SSID, WIFI_PASS);
      }

      // 2. Manage Blynk connection & run event loop (Module 9)
      if (blynkConfiguredClient && wifiConnected) {
        if (Blynk.connected()) {
          Blynk.run();
          blynkWasConnected = true;
        } else {
          if (blynkWasConnected) {
            safeLogf("[Blynk] Connection lost. Waiting to reconnect...\n");
            blynkWasConnected = false;
          }
          if (nowMs - lastBlynkAttemptMs >= BLYNK_RECONNECT_INTERVAL_MS) {
            lastBlynkAttemptMs = nowMs;
            safeLogf("[Blynk] Connecting to Blynk Cloud...\n");
            Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS);
          }
        }
      } else if (blynkWasConnected) {
        blynkWasConnected = false;
      }
    }

    // 3. Consume latest sensor data from sensorQueue and publish telemetry
    if (xQueueReceive(sensorQueue, &data, pdMS_TO_TICKS(50)) == pdTRUE) {
      bool pumpOn = false;
      bool autoMode = true;
      int threshold = DEFAULT_DRY_THRESHOLD;

      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        pumpOn = systemState.pumpOn;
        autoMode = systemState.autoMode;
        threshold = systemState.dryThreshold;
        xSemaphoreGive(stateMutex);
      }

      if (blynkConfiguredClient && Blynk.connected()) {
        Blynk.virtualWrite(VPIN_SOIL_MOISTURE, data.soilPercent);
        if (data.dhtValid) {
          Blynk.virtualWrite(VPIN_TEMPERATURE, data.temperatureC);
          Blynk.virtualWrite(VPIN_HUMIDITY, data.humidity);
        }
      }

      const char *netState = "OFFLINE";
      if (wifiConfigured) {
        if (WiFi.status() == WL_CONNECTED) {
          netState = (blynkConfiguredClient && Blynk.connected()) ? "BLYNK" : "WIFI";
        } else {
          netState = "WIFI_WAIT";
        }
      }

      if (data.dhtValid) {
        safeLogf("[Core %d][%s] Soil: %d%% (raw %d) | Temp: %.1f C | Hum: %.1f%% | Pump: %s | Auto: %s (<%d%%) | Heap: %u B\n",
                 xPortGetCoreID(),
                 netState,
                 data.soilPercent,
                 data.soilRaw,
                 data.temperatureC,
                 data.humidity,
                 pumpOn ? "ON" : "OFF",
                 autoMode ? "ON" : "OFF",
                 threshold,
                 ESP.getFreeHeap());
      } else {
        safeLogf("[Core %d][%s] Soil: %d%% (raw %d) | DHT11: READ ERR | Pump: %s | Auto: %s (<%d%%) | Heap: %u B\n",
                 xPortGetCoreID(),
                 netState,
                 data.soilPercent,
                 data.soilRaw,
                 pumpOn ? "ON" : "OFF",
                 autoMode ? "ON" : "OFF",
                 threshold,
                 ESP.getFreeHeap());
      }
    }

    // 4. Sync local pump/auto state changes back to Blynk (e.g., auto-start, safety timeout, serial)
    if (blynkConfiguredClient && Blynk.connected()) {
      bool pumpOn = lastSyncedPumpOn;
      bool autoMode = lastSyncedAutoMode;
      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        pumpOn = systemState.pumpOn;
        autoMode = systemState.autoMode;
        xSemaphoreGive(stateMutex);
      }

      if (syncPumpPending || (pumpOn != lastSyncedPumpOn)) {
        Blynk.virtualWrite(VPIN_PUMP_SWITCH, pumpOn ? 1 : 0);
        lastSyncedPumpOn = pumpOn;
        syncPumpPending = false;
      }

      if (syncAutoPending || (autoMode != lastSyncedAutoMode)) {
        Blynk.virtualWrite(VPIN_AUTO_MODE, autoMode ? 1 : 0);
        lastSyncedAutoMode = autoMode;
        syncAutoPending = false;
      }
    }

    // 5. Local Serial commands for debugging & offline verification
    //    '1' = Manual Pump ON, '0' = Manual Pump OFF, 'a' = Toggle Auto, 's' = Status
    while (Serial.available() > 0) {
      char c = static_cast<char>(Serial.read());
      if (c == '1') {
        sendPumpCommand(CMD_MANUAL_START, pdMS_TO_TICKS(50));
      } else if (c == '0') {
        sendPumpCommand(CMD_MANUAL_STOP, pdMS_TO_TICKS(50));
      } else if (c == 'a' || c == 'A') {
        bool newAuto = true;
        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
          systemState.autoMode = !systemState.autoMode;
          newAuto = systemState.autoMode;
          xSemaphoreGive(stateMutex);
        }
        syncAutoPending = true;
        safeLogf("[Serial] Auto Mode toggled -> %s\n", newAuto ? "ON" : "OFF");
      } else if (c == 's' || c == 'S') {
        bool pumpOn = false;
        bool autoMode = true;
        bool sleepEnabled = false;
        int threshold = DEFAULT_DRY_THRESHOLD;
        if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
          pumpOn = systemState.pumpOn;
          autoMode = systemState.autoMode;
          sleepEnabled = systemState.sleepEnabled;
          threshold = systemState.dryThreshold;
          xSemaphoreGive(stateMutex);
        }
        safeLogf("[Status] WiFi=%s | Blynk=%s | Pump=%s | Auto=%s | Sleep=%s | Thresh=%d%% | Heap=%u B\n",
                 (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : "DISCONNECTED",
                 (blynkConfiguredClient && Blynk.connected()) ? "CONNECTED" : "DISCONNECTED",
                 pumpOn ? "ON" : "OFF",
                 autoMode ? "ON" : "OFF",
                 sleepEnabled ? "ON" : "OFF",
                 threshold,
                 ESP.getFreeHeap());
      }
    }
  }
}

// ============================================================================
// Setup & Loop
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  // Initialize Relay OFF immediately to prevent accidental pump activation at boot
  pinMode(RELAY_PIN, OUTPUT);
  setRelayHardware(false);

  // Configure ADC for Soil Moisture Sensor
  analogReadResolution(12);
  pinMode(SOIL_PIN, INPUT);

  // Initialize DHT11
  dht.begin();

  // Create Synchronization Primitives (Module 4)
  stateMutex = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();

  // Create Queues (Module 3)
  sensorQueue = xQueueCreate(SENSOR_QUEUE_LEN, sizeof(SensorData));
  pumpCmdQueue = xQueueCreate(PUMP_CMD_QUEUE_LEN, sizeof(PumpCommand));

  // Create One-Shot Safety Software Timer (Module 5)
  wateringSafetyTimer = xTimerCreate(
      "WaterSafetyTmr",
      pdMS_TO_TICKS(MAX_WATERING_DURATION_MS),
      pdFALSE,  // One-shot timer
      nullptr,
      onWateringSafetyTimeout);

  if (!stateMutex || !serialMutex || !sensorQueue || !pumpCmdQueue || !wateringSafetyTimer) {
    Serial.println("[FATAL] Failed to allocate FreeRTOS resources!");
    while (true) {
      delay(1000);
    }
  }

  safeLogf("\n=== Smart Plant Watering (Phase 3: Wi-Fi & Blynk IoT) ===\n");
  safeLogf("Serial commands: '1' = Pump ON, '0' = Pump OFF, 'a' = Toggle Auto, 's' = Status\n");

  // Create Dual-Core FreeRTOS Tasks (Modules 1, 2, 7, 9)
  xTaskCreatePinnedToCore(
      TaskWateringControl,
      "TaskWateringCtrl",
      TASK_CONTROL_STACK,
      nullptr,
      TASK_CONTROL_PRIO,
      &taskControlHandle,
      CORE_APP);

  xTaskCreatePinnedToCore(
      TaskSensorRead,
      "TaskSensorRead",
      TASK_SENSOR_STACK,
      nullptr,
      TASK_SENSOR_PRIO,
      &taskSensorHandle,
      CORE_APP);

  xTaskCreatePinnedToCore(
      TaskBlynkWiFi,
      "TaskBlynkWiFi",
      TASK_BLYNK_STACK,
      nullptr,
      TASK_BLYNK_PRIO,
      &taskBlynkHandle,
      CORE_NET);
}

void loop() {
  // All application logic runs in FreeRTOS tasks; free the default loopTask.
  vTaskDelete(nullptr);
}
