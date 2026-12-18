# Smart Plant Watering (`IOT19-SmartPlantWatering`)

Automated ESP32-based smart plant irrigation system built with **FreeRTOS (Dual-Core)**, **Blynk IoT**, and **ESP32 Light Sleep** power management using **PlatformIO**.

**Group R-19** — *Real-Time Systems and Internet of Things, Department of Electrical Engineering, Universitas Indonesia*

| Member | Student ID | Role |
| :--- | :--- | :--- |
| **Jesaya Malau** | `2406409845` | Project Lead & Core FreeRTOS Architect |
| **Tomas Warren Wuisang** | `2406423963` | Wi-Fi & Blynk IoT Engineer |
| **Perry Tjahya** | `2406409965` | Power Management, Simulation & QA |

> Full project documentation and diagrams are also available in [Final_Project_Report_IOT19_SmartPlantWatering.pdf](./Final_Project_Report_IOT19_SmartPlantWatering.pdf) and [PLAN.md](./PLAN.md).

---

## Introduction

### Problem Statement
Manual watering of potted or indoor plants often leads to under-watering when owners are away or over-watering when soil is still moist. Simple timer-based automatic watering systems are also inaccurate because they do not measure actual soil moisture or ambient temperature and humidity.

From a firmware perspective, a single-loop Arduino sketch breaks down once Wi-Fi and cloud telemetry are added: blocking network reconnection inside the same loop as pump control can delay pump shutoff and cause water overflow, while keeping the Wi-Fi radio continuously active wastes power during long idle periods.

### Proposed Solution
To address both challenges, this project implements a dual-core **FreeRTOS** architecture on an **ESP32 NodeMCU (38-pin)**:
- **Core separation:** Real-time sensing, relay actuation, safety cutoff, and power management run on **Core 1**, isolated from **Core 0**, which handles non-blocking Wi-Fi station reconnection and Blynk Cloud communication.
- **Overflow protection:** A one-shot FreeRTOS software timer (`wateringSafetyTimer`) automatically forces the pump OFF after **8 seconds** of continuous operation, followed by a **15-second** cooldown before automatic watering can trigger again.
- **Remote monitoring & control:** Users can monitor soil moisture, air temperature, and air humidity via **Blynk IoT** (`V0`–`V6`) or USB Serial CLI, switch between Auto and Manual modes, adjust the dry-soil threshold, and enable **Power-Save** mode.
- **Power management:** When Power-Save is enabled and the system is idle for **20 seconds** with the pump OFF, the ESP32 cleanly pauses networking and enters **Light Sleep** for **10 seconds** using timer wakeup.

### Practicum Module Coverage (8 of 10 Modules)
The project satisfies the minimum requirement of 6 practicum modules (covering **Modules 1–5 and 7–9**):

| Module | Topic | Implementation in Firmware |
| :---: | :--- | :--- |
| **1** | Synchronous Multiprocessing | Tasks pinned explicitly across **Core 0** (`TaskBlynkWiFi`) and **Core 1** (`TaskWateringControl`, `TaskSensorRead`, `TaskPowerManager`) via `xTaskCreatePinnedToCore()`. |
| **2** | Task Management | Four dedicated FreeRTOS tasks with tiered priorities (`3`, `2`, `2`, `1`), explicit stack allocations (`4096` / `8192` bytes), and periodic timing via `vTaskDelayUntil()` / `vTaskDelay()`. |
| **3** | Memory Management & Queue | Thread-safe inter-task communication via `xQueueCreate()` (`sensorQueue` of depth `5`, `pumpCmdQueue` of depth `10`), drop-oldest queue overflow handling, and heap monitoring (`ESP.getFreeHeap()`). |
| **4** | Deadlock & Synchronization | `stateMutex` and `serialMutex` (`xSemaphoreCreateMutex()`) with bounded `200 ms` timeouts to prevent race conditions and deadlocks, plus binary semaphores (`netSleepAckSem`, `netWakeSem`) for cross-core sleep handshaking. |
| **5** | Software Timer | One-shot `wateringSafetyTimer` (`xTimerCreate()`) enforcing an `8000 ms` maximum watering duration without blocking inside the timer callback. |
| **7** | MQTT, HTTP, and Wi-Fi | Non-blocking ESP32 Wi-Fi Station (`WiFi.mode(WIFI_STA)`), `WiFi.setAutoReconnect(true)`, periodic reconnect (`10 s`), and controlled shutdown/resume across Light Sleep cycles. |
| **8** | Power Management | ESP32 Light Sleep (`esp_sleep_enable_timer_wakeup()`, `esp_light_sleep_start()`, `esp_sleep_get_wakeup_cause()`) managed by `TaskPowerManager` with safety guards. |
| **9** | IoT Platform (Blynk) | `BlynkSimpleEsp32.h` integration (`V0`–`V6`) for live telemetry, bidirectional pump/mode switches, and threshold slider control. |

---

## Implementation

### 1. Hardware Setup & Pinout (`ESP32 NodeMCU 38-Pin`)
The capacitive soil moisture sensor is connected to **GPIO 34 (`ADC1_CH6`)** instead of an `ADC2` pin because `ADC2` shares hardware with the ESP32 Wi-Fi driver and cannot be read reliably while Wi-Fi is active. The 5 V mini DC water pump is isolated from ESP32 GPIO pins through a 1-channel Active-LOW relay module.

| Component | ESP32 Pin / Interface | Wiring & Power Notes | Role |
| :--- | :--- | :--- | :--- |
| **ESP32 NodeMCU (38-Pin)** | Core 0 & Core 1, UART0 (`115200 bps`) | `5V` via USB / `VIN`, common `GND` | Main RTOS controller, sensors, relay & Wi-Fi |
| **DHT11 Sensor** | `GPIO 4` (Digital I/O) | `VCC -> 3.3V`, `GND -> GND`, `DATA -> GPIO 4` | Reads air temperature (`°C`) & humidity (`%`) every `2 s` |
| **Capacitive Soil Moisture** | `GPIO 34` (`ADC1_CH6`, input-only) | `VCC -> 3.3V`, `GND -> GND`, `AOUT -> GPIO 34` | 12-bit ADC (5-sample average; `DRY=3200`, `WET=1400` $\rightarrow$ `0–100%`) |
| **1-Channel Relay Module** | `GPIO 26` (Digital Output) | `VCC -> 5V (VIN)`, `GND -> GND`, `IN -> GPIO 26` | Active-LOW (`LOW = ON`, `HIGH = OFF`), initialized OFF at boot |
| **Mini DC Water Pump (3V–5V)** | Relay `COM` & `NO` | `5V -> COM`, `NO -> Pump (+)`, `Pump (-) -> GND` | Delivers water up to `8 s` max per cycle |

### 2. System Architecture

```mermaid
flowchart TB
    subgraph HW["Hardware Layer"]
        DHT["DHT11 (GPIO 4)"]
        SOIL["Soil Moisture (GPIO 34)"]
        RELAY["Relay Module (GPIO 26, Active-LOW)"]
        PUMP["Mini Water Pump (5V)"]
        RELAY --> PUMP
    end

    subgraph CORE1["Core 1: Sensing, Control & Power"]
        T_SENS["TaskSensorRead\n(Priority 2, 2s period)"]
        T_CTRL["TaskWateringControl\n(Priority 3)"]
        T_PWR["TaskPowerManager\n(Priority 1, 1s check)"]
        TMR["Software Timer:\nwateringSafetyTimer\n(One-Shot 8s)"]
    end

    subgraph IPC["FreeRTOS IPC & Synchronization"]
        Q_SENS[("sensorQueue (5)")]
        Q_CMD[("pumpCmdQueue (10)")]
        MTX["stateMutex & serialMutex"]
        SEM["netSleepAckSem & netWakeSem"]
    end

    subgraph CORE0["Core 0: Networking & Cloud"]
        T_BLYNK["TaskBlynkWiFi\n(Priority 2, Stack 8192 B)"]
    end

    CLOUD(("Blynk IoT App"))

    DHT --> T_SENS
    SOIL --> T_SENS
    T_SENS -->|SensorData| Q_SENS
    T_SENS -->|dry < threshold -> CMD_AUTO_START| Q_CMD

    Q_SENS -->|telemetry V0-V2| T_BLYNK
    T_BLYNK <-->|Wi-Fi STA| CLOUD
    T_BLYNK -->|V3 manual cmd| Q_CMD

    Q_CMD --> T_CTRL
    T_CTRL <--> MTX
    T_CTRL -->|ON / OFF| RELAY
    T_CTRL -->|reset / stop| TMR
    TMR -->|timeout -> CMD_SAFETY_TIMEOUT| Q_CMD

    T_PWR <--> MTX
    T_PWR <-->|pause/wake handshake| SEM
    SEM <--> T_BLYNK
    T_PWR -.->|idle >= 20s & Pump OFF| SLEEP["ESP32 Light Sleep\n(10s Timer Wakeup)"]
```

### 3. Software Structure (PlatformIO)
- [platformio.ini](./platformio.ini) — Target `nodemcu-32s` (`espressif32`, Arduino framework) with `adafruit/DHT sensor library@^1.4.6`, `adafruit/Adafruit Unified Sensor@^1.1.14`, and `blynkkk/Blynk@^1.3.2`.
- [include/config.h](./include/config.h) — Pin definitions, soil calibration constants, virtual pin mappings, timing limits, FreeRTOS stack/priority settings, and optional `__has_include("secrets.h")` loading with offline-safe placeholders.
- [include/system_types.h](./include/system_types.h) — `SensorData`, `PumpCommandType`, `PumpCommand`, and `SystemState`.
- [include/secrets.example.h](./include/secrets.example.h) — Template for `BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME`, `BLYNK_AUTH_TOKEN`, `WIFI_SSID`, and `WIFI_PASS` (`include/secrets.h` is gitignored).
- [src/main.cpp](./src/main.cpp) — Full firmware implementation across all four phases:
  - **Phase 2 (`TaskSensorRead`, `TaskWateringControl`, `wateringSafetyTimer`)**: Samples soil ADC & DHT11 every `2 s`, evaluates auto-watering (`soilPercent < dryThreshold` + `15 s` cooldown), and enforces an `8 s` safety cutoff.
  - **Phase 3 (`TaskBlynkWiFi`)**: Manages non-blocking Wi-Fi & Blynk Cloud connectivity, publishes `V0`–`V2`, handles `BLYNK_WRITE(V3..V6)`, syncs local state changes back to Blynk (`V3`–`V5`), and exposes Serial CLI commands (`1` = Pump ON, `0` = Pump OFF, `a` = Toggle Auto, `p` = Toggle Power-Save, `s` = Status).
  - **Phase 4 (`TaskPowerManager`)**: Enters `10 s` Light Sleep only when `sleepEnabled == true`, `pumpOn == false`, `idle >= 20 s`, no auto-watering is due, `pumpCmdQueue` is empty, `wateringSafetyTimer` is inactive, and `TaskBlynkWiFi` acknowledges Wi-Fi/Blynk disconnect (`WIFI_OFF`).

### 4. Blynk IoT Virtual Pins (Datastreams)

| Virtual Pin | Data Type | Range | Widget | Direction & Function |
| :---: | :--- | :--- | :--- | :--- |
| `V0` | Integer | `0 – 100` | Gauge / Chart | ESP32 $\rightarrow$ Cloud: Soil Moisture (`%`) |
| `V1` | Double | `0 – 50` | Gauge / Value | ESP32 $\rightarrow$ Cloud: Air Temperature (`°C`) |
| `V2` | Double | `0 – 100` | Gauge / Value | ESP32 $\rightarrow$ Cloud: Air Humidity (`%`) |
| `V3` | Integer | `0 – 1` | Switch | Bidirectional: Manual Pump Control (auto-resets to `0` on 8 s safety timeout) |
| `V4` | Integer | `0 – 1` | Switch | Bidirectional: Auto-Watering Mode (`1` = Auto, `0` = Manual Only) |
| `V5` | Integer | `0 – 1` | Switch | Bidirectional: Power-Save / Light Sleep Mode (`1` = Enabled, `0` = Disabled) |
| `V6` | Integer | `10 – 80` | Slider | Cloud $\rightarrow$ ESP32: Dry Soil Threshold (`%`, default `35%`) |

### 5. Build & Upload Instructions (PlatformIO)
1. Copy the credentials template:
   ```powershell
   Copy-Item include\secrets.example.h include\secrets.h
   ```
2. Edit `include/secrets.h` with your 2.4 GHz Wi-Fi credentials and Blynk IoT Template/Auth Token (if omitted, firmware still compiles and runs in offline Serial mode).
3. Build, upload, and monitor via PlatformIO:
   ```powershell
   pio run
   pio run -t upload
   pio device monitor
   ```

---

## Testing and Evaluation

### 1. Verification Setup
Verification combined **PlatformIO static compilation** (`nodemcu-32s`) with **live dual-core runtime simulation on Wokwi ESP32**. For simulator compatibility in Wokwi, a virtual `DHT22` sensor (`GPIO 4`), a potentiometer at 50% (`GPIO 34`, raw ADC `200` $\rightarrow$ `100%`), a 1-channel relay module (`GPIO 26`), and `Wokwi-GUEST` Wi-Fi were used, while repository source code targets the physical `DHT11` and `secrets.h` configuration.

### 2. Test Results

| Test Case | Target Verified | Observed Output | Status |
| :--- | :--- | :--- | :---: |
| **PlatformIO Build** | `pio run` (`nodemcu-32s`) | Compiled cleanly (`RAM: 8.7%` / `28,356 B` of `327,680 B`, `Flash: 30.3%` / `396,549 B` of `1,310,720 B`) | **PASS** |
| **Test A: Boot & Sensor Telemetry** | Startup, Wi-Fi STA, DHT, Soil ADC | Phase 4 banner printed; Wi-Fi connected (`IP: 10.10.0.2`, `RSSI: -91 dBm`); `Temp: 24.0 C`, `Hum: 40.0%`, `Soil: 100% (raw 200)` every `2 s` | **PASS** |
| **Test B: Safety Timeout Under Power-Save** | Manual Pump `ON` (`'1'`) while Power-Save `ON` (`'p'`) | Relay activated (`MANUAL_START`), remained ON for full `8 s`, automatically turned OFF via `SAFETY_TIMEOUT (Max duration reached)`, and Light Sleep stayed blocked while pump ran | **PASS** |
| **Test C: Light Sleep & Wakeup** | `20 s` idle $\rightarrow$ `10 s` Light Sleep $\rightarrow$ wakeup | Entered Light Sleep (`cycle #1`), woke via `Cause: TIMER, Err: 0`, and automatically reconnected to `Wokwi-GUEST` (`10.10.0.2`) | **PASS** |
| **Test D: Multi-Cycle Stability** | Repeated sleep/wake cycles & `'s'` status command | Completed sleep cycles `#1`–`#4` with no crash or watchdog reset; `'s'` reported `WiFi=10.10.0.2`, `Sleep=ON (cycles=3..4)` | **PASS** |

### 3. Evaluation
- **Real-time safety isolation works as designed:** Separating Core 1 control from Core 0 networking ensured that Wi-Fi connection activity never delayed the `8 s` `SAFETY_TIMEOUT` cutoff, and Light Sleep never interrupted an active watering cycle.
- **Memory stability across sleep cycles:** Free heap remained steady across 4 consecutive sleep/wake cycles (`~215,656–215,684 B` while Wi-Fi was active, temporarily rising to `~248,640–248,752 B` while Wi-Fi was turned off during sleep, then returning to `~215.6 KB` after reconnection), indicating no memory leaks.
- **Remaining physical hardware validation steps:**
  1. Calibrate `SOIL_ADC_DRY` and `SOIL_ADC_WET` in [include/config.h](./include/config.h) using the physical capacitive soil sensor in dry air vs. wet soil/water.
  2. Populate `include/secrets.h` with live Wi-Fi and Blynk Auth Token credentials to test `V0`–`V6` end-to-end on Blynk Cloud.
  3. Conduct full physical water-flow testing with the 5 V mini DC pump and document the assembled circuit photos.

---

## Conclusion

The **Smart Plant Watering (`IOT19-SmartPlantWatering`)** system was successfully designed, built in **PlatformIO**, and verified through **Wokwi ESP32 dual-core simulation**. The firmware integrates **8 of 10 practicum modules**—dual-core FreeRTOS multiprocessing, task management, queues, mutexes and binary semaphores, a one-shot software safety timer, Wi-Fi station management, Light Sleep power management, and Blynk IoT integration.

The implementation compiles cleanly (`8.7%` RAM, `30.3%` Flash) and passes all verification scenarios, including deterministic `2 s` sensor sampling, exact `8 s` safety pump shutoff even when Power-Save is enabled, safe `10 s` Light Sleep after `20 s` idle, and reliable Wi-Fi reconnection with stable heap usage across repeated sleep cycles.

---

## References

1. Espressif Systems, *ESP32 Series Datasheet*, Version 4.8, Espressif Systems, 2024. [https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf](https://www.espressif.com/sites/default/files/documentation/esp32_datasheet_en.pdf)
2. Espressif Systems, *ESP-IDF Programming Guide: Sleep Modes (Light Sleep and Deep Sleep)*, Espressif Systems, 2025. [https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/sleep_modes.html](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/sleep_modes.html)
3. Espressif Systems, *ESP-IDF Programming Guide: FreeRTOS (IDF) Dual-Core Symmetric Multiprocessing*, Espressif Systems, 2025. [https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/freertos_idf.html](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/freertos_idf.html)
4. R. Barry, *Mastering the FreeRTOS Real Time Kernel: A Hands-On Tutorial Guide*, Real Time Engineers Ltd., 2016. [https://www.freertos.org/Documentation/02-Kernel/07-Books-and-manual/01-RTOS_book](https://www.freertos.org/Documentation/02-Kernel/07-Books-and-manual/01-RTOS_book)
5. Aosong Electronics Co., Ltd., *DHT11 Humidity & Temperature Sensor Datasheet*. [https://www.mouser.com/datasheet/2/758/DHT11-Technical-Data-Sheet-Translated-Version-1143054.pdf](https://www.mouser.com/datasheet/2/758/DHT11-Technical-Data-Sheet-Translated-Version-1143054.pdf)
6. Adafruit Industries, *Adafruit DHT Sensor Library and Unified Sensor Driver (v1.4.6 / v1.1.14)*, GitHub Repository, 2024. [https://github.com/adafruit/DHT-sensor-library](https://github.com/adafruit/DHT-sensor-library)
7. Blynk Technologies Inc., *Blynk IoT Platform Documentation: Virtual Pins, Datastreams, and ESP32 Arduino Library (v1.3.2)*, Blynk Inc., 2025. [https://docs.blynk.io/en/](https://docs.blynk.io/en/)
8. PlatformIO Labs, *PlatformIO Espressif 32 Development Platform Documentation*, PlatformIO, 2025. [https://docs.platformio.org/en/latest/platforms/espressif32.html](https://docs.platformio.org/en/latest/platforms/espressif32.html)
9. Wokwi, *Wokwi Online ESP32 Simulator and Wi-Fi Simulation Guide*, Wokwi, 2025. [https://docs.wokwi.com/guides/esp32](https://docs.wokwi.com/guides/esp32)
