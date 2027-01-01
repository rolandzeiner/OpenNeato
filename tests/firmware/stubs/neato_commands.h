#pragma once
#include "Arduino.h"
#include "json_fields.h"
struct RobotState {
    String uiState, robotState;
};
struct ErrorData {
    bool hasError = false;
};
struct ChargerData {
    int fuelPercent = 80;
    bool chargingActive = false;
};
struct MotorData {
    int brushRPM = 1400;
};
struct RobotPosData {
    String raw;
};
