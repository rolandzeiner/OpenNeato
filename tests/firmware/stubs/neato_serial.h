#pragma once
#include "neato_commands.h"
// Answers at once, from what the test has set
struct NeatoSerial {
    RobotState state;
    RobotPosData pos;
    bool answers = true;
    void getState(std::function<void(bool, const RobotState&)> cb) { cb(answers, state); }
    void getErr(std::function<void(bool, const ErrorData&)> cb) { cb(true, {}); }
    void getCharger(std::function<void(bool, const ChargerData&)> cb) { cb(true, {}); }
    void getMotors(std::function<void(bool, const MotorData&)> cb) { cb(true, {}); }
    void getRobotPos(bool, std::function<void(bool, const RobotPosData&)> cb) { cb(true, pos); }
};
