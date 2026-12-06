# Smart Plant Watering — Project Plan (Kelompok 19)

**Deadline Pengumpulan:** 6 Desember 2026, 23:59 WIB  
**Periode Presentasi:** 7 – 12 Desember 2026  
**Repository Name:** `IOT19-SmartPlantWatering` (Public GitHub Repo — no force push; regular commits from all members)

---

## 1. Project Overview

**Smart Plant Watering** is an automated ESP32-based plant irrigation system that monitors soil moisture, air temperature, and air humidity. When soil becomes dry, it automatically activates a mini DC water pump via a relay module with a **maximum watering duration limit** (via FreeRTOS Software Timer) to prevent overflow. Users can monitor live sensor readings and remotely control watering through **Blynk IoT**, while **ESP32 Light Sleep** reduces power consumption during idle periods.

---

## 2. Hardware Setup & Pinout (ESP32 NodeMCU 38-Pin)

| Component | ESP32 Pin | Power / Wiring Notes |
| :--- | :--- | :--- |
| **DHT11 (Data)** | `GPIO 4` | `VCC` → `3.3V`, `GND` → `GND`, `OUT` → `GPIO 4` |
| **Capacitive Soil Moisture (`AOUT`)** | `GPIO 34` | `ADC1_CH6` (input-only, safe with Wi-Fi). `VCC` → `3.3V`, `GND` → `GND` |
| **1-Channel Relay Module (`IN`)** | `GPIO 26` | `VCC` → `5V (VIN)`, `GND` → `GND`, `IN` → `GPIO 26` |
| **Mini DC Water Pump (3V–5V)** | Relay `COM` & `NO` | `5V` → Relay `COM`, Relay `NO` → Pump `+`, Pump `-` → `GND` |

> **Safety Warning:** Never connect the mini water pump directly to an ESP32 GPIO pin. Always switch it through the relay module's `COM`/`NO` terminals.  
> **Relay Polarity:** Most 1-channel relay modules are **Active-LOW** (`LOW` = ON, `HIGH` = OFF). We will keep a `RELAY_ACTIVE_LOW` constant in code to easily switch if needed.

---

## 3. Practicum Module Mapping (8 Modules Covered, Min. 6 Required)

- [x] **Modul 1 — Synchronous Multiprocessing:** Pin tasks across ESP32 dual cores using `xTaskCreatePinnedToCore()` (**Core 0**: Wi-Fi/Blynk, **Core 1**: Sensors, Control, Power).
- [x] **Modul 2 — Task Management:** Dedicated FreeRTOS tasks with assigned priorities and periodic timing (`vTaskDelay` / `vTaskDelayUntil`).
- [x] **Modul 3 — Memory Management & Queue:** `xQueueCreate()` for `sensorQueue` (`SensorData`) and `pumpCmdQueue` (`PumpCommand`), plus explicit task stack allocation.
- [x] **Modul 4 — Deadlock & Synchronization:** `xSemaphoreCreateMutex()` (`stateMutex`) to protect shared system state (pump status, auto/manual mode, threshold, sleep flag) and prevent race conditions.
- [x] **Modul 5 — Software Timer:** `xTimerCreate()` one-shot `wateringSafetyTimer` to automatically shut off the pump after max duration (e.g., 5–10s) so water never overflows.
- [x] **Modul 7 — MQTT, HTTP, Wi-Fi:** ESP32 Wi-Fi station connection & automatic reconnect handling.
- [x] **Modul 8 — Power Management:** ESP32 Light Sleep (`esp_sleep_enable_timer_wakeup()` + `esp_light_sleep_start()`) triggered when idle and pump is OFF.
- [x] **Modul 9 — IoT Platform (Blynk):** Blynk IoT dashboard for live telemetry, manual watering control, auto-mode toggle, and power-save toggle.

---

## 4. System Architecture

```mermaid
flowchart TB
    subgraph HW["Hardware Layer"]
        DHT["DHT11 (GPIO 4)"]
        SOIL["Soil Moisture (GPIO 34)"]
        RELAY["Relay Module (GPIO 26)"]
        PUMP["Mini Water Pump (5V)"]
        RELAY --> PUMP
    end

    subgraph CORE1["Core 1: Sensing, Control & Power"]
        T_SENS["TaskSensorRead\n(Priority 2)"]
        T_CTRL["TaskWateringControl\n(Priority 3)"]
        T_PWR["TaskPowerManager\n(Priority 1)"]
        TMR["Software Timer:\nwateringSafetyTimer\n(One-Shot Max Duration)"]
    end

    subgraph IPC["FreeRTOS IPC & Sync"]
        Q_SENS[("sensorQueue")]
        Q_CMD[("pumpCmdQueue")]
        MTX["stateMutex"]
    end

    subgraph CORE0["Core 0: Networking & Cloud"]
        T_BLYNK["TaskBlynkWiFi\n(Priority 2)"]
    end

    CLOUD(("Blynk IoT App"))

    DHT --> T_SENS
    SOIL --> T_SENS
    T_SENS -->|push SensorData| Q_SENS

    Q_SENS -->|telemetry| T_BLYNK
    T_SENS -->|dry -> AUTO_START| Q_CMD
    T_BLYNK <-->|Wi-Fi| CLOUD
    T_BLYNK -->|manual cmd| Q_CMD

    Q_CMD --> T_CTRL
    T_CTRL <--> MTX
    T_CTRL -->|ON / OFF| RELAY
    T_CTRL -->|start on Pump ON| TMR
    TMR -->|timeout -> SAFETY_TIMEOUT| Q_CMD

    T_PWR <--> MTX
    T_PWR -.->|when idle & Pump OFF| SLEEP["ESP32 Light Sleep\n(Timer Wakeup)"]
```

### FreeRTOS Components Summary

| Component | Type | Core / Priority | Responsibility |
| :--- | :--- | :--- | :--- |
| `TaskWateringControl` | Task | Core 1, Prio 3 | Processes `pumpCmdQueue`, controls Relay (`GPIO 26`), starts/stops `wateringSafetyTimer`, enforces cooldown. |
| `TaskSensorRead` | Task | Core 1, Prio 2 | Reads DHT11 & Soil Moisture every ~2s, pushes `SensorData` to `sensorQueue`, triggers `AUTO_START` if dry & Auto Mode is ON. |
| `TaskBlynkWiFi` | Task | Core 0, Prio 2 | Manages Wi-Fi & `Blynk.run()`, publishes telemetry from `sensorQueue`, forwards Blynk switch events to `pumpCmdQueue`. |
| `TaskPowerManager` | Task | Core 1, Prio 1 | Monitors idle time; when Power-Save is ON and pump is OFF, enters `esp_light_sleep_start()` for a set interval, then wakes & resumes. |
| `wateringSafetyTimer` | Software Timer | One-Shot (e.g., 8s) | Forces pump OFF (`SAFETY_TIMEOUT`) if watering exceeds max duration. |
| `sensorQueue` | Queue | — | Carries `SensorData { soilPercent, soilRaw, tempC, humidity }` from `TaskSensorRead` to `TaskBlynkWiFi`. |
| `pumpCmdQueue` | Queue | — | Carries `PumpCommand { AUTO_START, MANUAL_START, MANUAL_STOP, SAFETY_TIMEOUT }` to `TaskWateringControl`. |
| `stateMutex` | Mutex | — | Guards shared `SystemState { pumpOn, autoMode, sleepEnabled, dryThreshold, lastWateringMs }`. |

---

## 5. Blynk IoT Virtual Pins (Datastreams)

| Virtual Pin | Data Type | Range | Widget | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| `V0` | Integer | `0 – 100` | Gauge / Chart | Soil Moisture (`%`) |
| `V1` | Double | `0 – 50` | Gauge / Value | Air Temperature (`°C`) |
| `V2` | Double | `0 – 100` | Gauge / Value | Air Humidity (`%`) |
| `V3` | Integer | `0 – 1` | Switch | Manual Pump Control (synced with actual pump state) |
| `V4` | Integer | `0 – 1` | Switch | Auto-Watering Mode (`1` = Auto, `0` = Manual Only) |
| `V5` | Integer | `0 – 1` | Switch | Power-Save / Light Sleep Mode (`1` = Enabled, `0` = Disabled) |
| `V6` *(optional)* | Integer | `10 – 80` | Slider | Dry Soil Threshold (`%`) |

---

## 6. Libraries (`platformio.ini`)

> Confirm with lab assistant if any library outside the practicum list needs approval.

- `adafruit/DHT sensor library` (+ `adafruit/Adafruit Unified Sensor`) — for DHT11
- `blynkkk/Blynk` — for Blynk IoT
- Built-in ESP32 Arduino libraries: `WiFi.h`, `esp_sleep.h`, `freertos/FreeRTOS.h`, `freertos/task.h`, `freertos/queue.h`, `freertos/semphr.h`, `freertos/timers.h`

---

## 7. Implementation & Testing Roadmap

### Phase 1: Hardware Sanity Check & Calibration (No Wi-Fi / No RTOS yet)
- [ ] Wire Relay module to `GPIO 26` and verify Active-LOW vs Active-HIGH behavior (click test without water first).
- [ ] Read DHT11 on `GPIO 4` and verify valid Temperature & Humidity readings on Serial Monitor.
- [ ] Calibrate Soil Moisture sensor on `GPIO 34`: record **DRY raw ADC value** (in air/dry soil) and **WET raw ADC value** (in wet soil/water) to map accurately to `0–100%`.

### Phase 2: FreeRTOS Core & Safety Cutoff (Modules 1–5)
- [ ] Implement `TaskSensorRead`, `TaskWateringControl`, `sensorQueue`, `pumpCmdQueue`, and `stateMutex`.
- [ ] Implement `wateringSafetyTimer` (one-shot max duration + cooldown) and test that the pump automatically shuts off even if the soil sensor stays dry.

### Phase 3: Wi-Fi & Blynk Integration (Modules 7 & 9)
- [ ] Set up Blynk IoT Template & Datastreams (`V0`–`V5`/`V6`).
- [ ] Implement `TaskBlynkWiFi` on Core 0.
- [ ] Test live telemetry updates and remote Manual/Auto pump switching.

### Phase 4: Light Sleep Power Management (Module 8)
- [ ] Implement `TaskPowerManager` with `esp_sleep_enable_timer_wakeup()` and `esp_light_sleep_start()`.
- [ ] Verify clean wake-up, Wi-Fi/Blynk reconnection, and that sleep never triggers while the pump is running.

### Phase 5: Integration Testing & Deliverables (Due Dec 6, 23:59 WIB)
- [ ] Full end-to-end physical test with water + plant (or wet/dry cups).
- [ ] Take clear photos of the real circuit for the repo & report.
- [ ] Verify all group members have regular commits on GitHub (`IOT19-SmartPlantWatering`).
- [ ] Write `README.md` with required sections: `Introduction`, `Implementation`, `Testing and Evaluation`, `Conclusion`, `References`.
- [ ] Complete final report (`.pdf`) using the Emas template and upload to GitHub.
