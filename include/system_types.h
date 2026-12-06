#ifndef SYSTEM_TYPES_H
#define SYSTEM_TYPES_H

#include <Arduino.h>

// Sensor snapshot passed through sensorQueue
struct SensorData {
  int soilRaw;
  int soilPercent;
  float temperatureC;
  float humidity;
  bool dhtValid;
  uint32_t timestampMs;
};

// Command types sent to TaskWateringControl via pumpCmdQueue
enum PumpCommandType {
  CMD_AUTO_START = 0,
  CMD_MANUAL_START,
  CMD_MANUAL_STOP,
  CMD_SAFETY_TIMEOUT
};

struct PumpCommand {
  PumpCommandType type;
};

// Shared system state protected by stateMutex
struct SystemState {
  bool pumpOn;
  bool autoMode;
  bool sleepEnabled;
  bool sleepInProgress;
  int dryThreshold;
  uint32_t lastWateringStopMs;
  uint32_t lastActivityMs;
  uint32_t sleepCycleCount;
  SensorData latestSensor;
};

#endif // SYSTEM_TYPES_H
