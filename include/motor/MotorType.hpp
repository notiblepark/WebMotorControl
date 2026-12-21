#pragma once

#include <string>
#include <vector>


enum class OperationMode
{
    Individual,
    Module
};

struct MotorState {
    int no = 0;
    int can_id = 0;

    std::string type = "-";
    std::string status = "DISCONNECTED";

    double pos = 0.0;
    double vel = 0.0;
    double cur = 0.0;

    double target_pos = 0.0;
    double target_vel = 0.0;
    double target_cur = 0.0;

    int error = 0;
};

struct SystemState {
    std::string server = "ONLINE";
    std::string can = "WAIT";

    std::string operation_mode = "individual";

    std::string event;
    std::string log = "C++ server started";

    int selected_motor_no = -1;
    int selected_motor_can_id = -1;

    bool motor_realtime_enabled = false;

    std::vector<MotorState> motors;
};

struct ModuleMotorCommand
{
    int order = 0;
    int motor_no = -1;
    int motor_can_id = -1;

    double target_1 = 0.0;
    double target_2 = 0.0;

    double limit_speed = 0.0;
    double limit_current = 0.0;
};

struct MotorCommand {
    std::string op;

    int motor_no = -1;
    int motor_can_id = -1;
    int can_id_new = -1;

    std::string control_mode;
    std::string operation_mode;

    double target_value = 0.0;
    double limit_speed = 0.0;
    double limit_current = 0.0;

    // stall time, over voltage 등 단일 설정값
    double value = 0.0;

    // Module Control
    int target_move_time_ms = 0;
    int next_motor_delay_ms = 0;
    int repeat_count = 0;

    std::vector<ModuleMotorCommand> module_motors;
};