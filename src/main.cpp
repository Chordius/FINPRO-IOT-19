#include <Arduino.h>
#include <DHT.h>
#include <stdarg.h>

#include "config.h"
#include "system_types.h"

// ============================================================================
// Peripherals
// ============================================================================
DHT dht(DHT_PIN, DHT_TYPE);

// ============================================================================
// FreeRTOS Handles (Modules 1 - 5)
// ============================================================================
static QueueHandle_t sensorQueue = nullptr;
static QueueHandle_t pumpCmdQueue = nullptr;
static SemaphoreHandle_t stateMutex = nullptr;
static SemaphoreHandle_t serialMutex = nullptr;
static TimerHandle_t wateringSafetyTimer = nullptr;

static TaskHandle_t taskSensorHandle = nullptr;
static TaskHandle_t taskControlHandle = nullptr;
static TaskHandle_t taskTelemetryHandle = nullptr;

// Shared state (MUST only be accessed while holding stateMutex)
static SystemState systemState = {
  .pumpOn = false,
  .autoMode = true,
  .sleepEnabled = false,
  .dryThreshold = DEFAULT_DRY_THRESHOLD,
  .lastWateringStopMs = 0,
  .latestSensor = {0, 0, 0.0f, 0.0f, false, 0}
};

// ============================================================================
// Helper Functions
// ============================================================================
static void safeLogf(const char *fmt, ...) {
  char buf[192];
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

// ============================================================================
// Module 5: Software Timer Callback (Max Watering Duration Safety Cutoff)
// ============================================================================
static void onWateringSafetyTimeout(TimerHandle_t xTimer) {
  (void)xTimer;
  // Never block inside a FreeRTOS timer callback; push timeout command to queue.
  sendPumpCommand(CMD_SAFETY_TIMEOUT, 0);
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
      safeLogf("[Control] Pump %s | Reason: %s\n",
               newPumpState ? "ON" : "OFF",
               reason);
    }
  }
}

// ============================================================================
// Task 3: Core 0 Telemetry & Serial Command Handler
// (Will be extended with Wi-Fi + Blynk in Phase 3)
// ============================================================================
static void TaskTelemetryAndSerial(void *pvParameters) {
  (void)pvParameters;
  SensorData data;

  for (;;) {
    // 1. Consume latest sensor data from sensorQueue
    if (xQueueReceive(sensorQueue, &data, pdMS_TO_TICKS(200)) == pdTRUE) {
      bool pumpOn = false;
      bool autoMode = true;
      int threshold = DEFAULT_DRY_THRESHOLD;

      if (xSemaphoreTake(stateMutex, pdMS_TO_TICKS(MUTEX_TIMEOUT_MS)) == pdTRUE) {
        pumpOn = systemState.pumpOn;
        autoMode = systemState.autoMode;
        threshold = systemState.dryThreshold;
        xSemaphoreGive(stateMutex);
      }

      if (data.dhtValid) {
        safeLogf("[Core %d] Soil: %d%% (raw %d) | Temp: %.1f C | Hum: %.1f%% | Pump: %s | Auto: %s (<%d%%) | Heap: %u B\n",
                 xPortGetCoreID(),
                 data.soilPercent,
                 data.soilRaw,
                 data.temperatureC,
                 data.humidity,
                 pumpOn ? "ON" : "OFF",
                 autoMode ? "ON" : "OFF",
                 threshold,
                 ESP.getFreeHeap());
      } else {
        safeLogf("[Core %d] Soil: %d%% (raw %d) | DHT11: READ ERR | Pump: %s | Auto: %s (<%d%%) | Heap: %u B\n",
                 xPortGetCoreID(),
                 data.soilPercent,
                 data.soilRaw,
                 pumpOn ? "ON" : "OFF",
                 autoMode ? "ON" : "OFF",
                 threshold,
                 ESP.getFreeHeap());
      }
    }

    // 2. Local Serial test commands for Phase 2 verification
    //    '1' = Manual Pump ON, '0' = Manual Pump OFF, 'a' = Toggle Auto Mode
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
        safeLogf("[Serial] Auto Mode toggled -> %s\n", newAuto ? "ON" : "OFF");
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

  safeLogf("\n=== Smart Plant Watering (Phase 2: FreeRTOS Core) ===\n");
  safeLogf("Serial commands: '1' = Pump ON, '0' = Pump OFF, 'a' = Toggle Auto\n");

  // Create Dual-Core FreeRTOS Tasks (Modules 1 & 2)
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
      TaskTelemetryAndSerial,
      "TaskTelemetry",
      TASK_TELEMETRY_STACK,
      nullptr,
      TASK_TELEMETRY_PRIO,
      &taskTelemetryHandle,
      CORE_NET);
}

void loop() {
  // All application logic runs in FreeRTOS tasks; free the default loopTask.
  vTaskDelete(nullptr);
}
