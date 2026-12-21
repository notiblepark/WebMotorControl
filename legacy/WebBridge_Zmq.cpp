/*#include "WebBridge_Zmq.h"

#include <Windows.h>
#include <iostream>
#include <memory>
#include <string>
#include <mutex>

#include <nlohmann/json.hpp>
#include <zmq.hpp>

#include "MotorController_MyActuator.h"

namespace
{
    std::unique_ptr<zmq::context_t> g_context;
    std::unique_ptr<zmq::socket_t> g_statePublisher;
    std::unique_ptr<zmq::socket_t> g_commandReceiver;

    std::mutex g_publishMutex;

    void HandleWebMotorScanMotor( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorRequestSystemState( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorStartMotorRealtime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorStopMotorRealtime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorSetCANid( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorSetOrigin( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorGoHome( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled); 
    void HandleWebMotorControl( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);      
    void HandleWebMotorStop( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorSetStallTime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled);
    void HandleWebMotorSetOverVoltage( const nlohmann::json& command, bool canReady,std::atomic<bool>& motorRealtimeEnabled);

    const char* MotorTypeToString(int motorType)
    {
        switch (motorType)
        {
            case MYACTUATOR_MOTOR_TYPE_V4:
                return "V4";
            case MYACTUATOR_MOTOR_TYPE_BIONIC:
                return "BIONIC";
            default:
                return "UNKNOWN";
        }
    }

    void ProcessWebCommand(const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::string op = command.value("op", "");

        if (op == "scan_motor")
        {
            HandleWebMotorScanMotor(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "request_system_state")
        {
            HandleWebMotorRequestSystemState(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "start_motor_realtime")
        {
            HandleWebMotorStartMotorRealtime(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "stop_motor_realtime")
        {
            HandleWebMotorStopMotorRealtime(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "set_can_id")
        {
            HandleWebMotorSetCANid(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "set_origin")
        {
            HandleWebMotorSetOrigin(command, canReady, motorRealtimeEnabled);
        } 
        else if (op == "go_home")
        {
            HandleWebMotorGoHome(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "motor_control")
        {
            HandleWebMotorControl(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "motor_stop")
        {
            HandleWebMotorStop(command, canReady, motorRealtimeEnabled);
        }
        else if (op == "set_motor_stall_time")
        {
            HandleWebMotorSetStallTime(command, canReady, motorRealtimeEnabled );
        }
        else if (op == "set_motor_over_voltage")
        {
            HandleWebMotorSetOverVoltage(command, canReady, motorRealtimeEnabled);
        }      
    }

    void HandleWebMotorScanMotor( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] scan_motor" << std::endl;

        motorRealtimeEnabled.store(false);

        WebBridge_PublishSystemState(canReady, "Realtime motor state stopped for motor scan.", false );

        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Motor scan skipped. USB2CAN is offline.");
            return;
        }

        MyActuator_ScanMotor();
        Sleep(300);
        MyActuator_SortDetectedMotorListByCanId();
        MyActuator_DisplayMotorList();
        WebBridge_PublishMotorScanState(canReady);
    }

    void HandleWebMotorRequestSystemState( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] request_system_state" << std::endl;
        WebBridge_PublishSystemState(canReady, "System state requested.");
    }

    void HandleWebMotorStartMotorRealtime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] start_motor_realtime" << std::endl;

        if (!canReady)
        {
            motorRealtimeEnabled.store(false);

            WebBridge_PublishSystemState( false, "Realtime motor state skipped. USB2CAN is offline.", false);
            return;
        }

        motorRealtimeEnabled.store(true);

        WebBridge_PublishSystemState(canReady, "Realtime motor state started.", true);
    }

    void HandleWebMotorStopMotorRealtime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] stop_motor_realtime" << std::endl;

        motorRealtimeEnabled.store(false);

        WebBridge_PublishSystemState(canReady, "Realtime motor state stopped.", false);
    }

    void HandleWebMotorSetCANid( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] set_can_id" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Set CAN ID skipped. USB2CAN is offline.");
            return;
        }

        int motorNo  = command.value("motor_no", -1);
        int motorCanId  = command.value("motor_can_id", -1);
        int newCanId = command.value("can_id_new", -1);

        if (motorCanId  <= 0 || newCanId <= 0)
        {
            WebBridge_PublishSystemState(canReady, "Set CAN ID failed. Invalid CAN ID.");
            return;
        }

        if (motorCanId  == newCanId)
        {
            WebBridge_PublishSystemState(canReady, "Set CAN ID skipped. Same CAN ID.");
            return;
        }

        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(motorNo-1, &motorState))
        {
            return;
        }

        if(motorState.motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            MyActuator_V4_WriteCANID( motorCanId, newCanId, MYACTUATOR_V4_INDEX_SINGLE_COMMAND );
        }
        else if(motorState.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            MyActuator_Bionic_CANidSetting(motorCanId, newCanId);
        }
        
        Sleep(300);

        MyActuator_ScanMotor();
        Sleep(300);
        MyActuator_SortDetectedMotorListByCanId();
        MyActuator_DisplayMotorList();

        WebBridge_PublishMotorScanState(canReady);
        WebBridge_PublishSystemState(canReady, "Set CAN ID command sent.");
    }
    
    void HandleWebMotorSetOrigin( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] set_origin" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Set origin skipped. USB2CAN is offline.");
            return;
        }

        int motorNo = command.value("motor_no", -1);
        int motorCanId = command.value("motor_can_id", -1);

        std::cout << "motor_no " << motorNo
                << " motor_can_id " << motorCanId
                << " set current position as origin" << std::endl;

        if (motorNo <= 0 || motorCanId <= 0)
        {
            WebBridge_PublishSystemState(canReady, "Set origin failed. Invalid motor.");
            return;
        }

        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(motorNo - 1, &motorState))
        {
            WebBridge_PublishSystemState(canReady, "Set origin failed. Motor not found.");
            return;
        }

        if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            MyActuator_V4_WriteMultiEncoderOffsetPositionAsCurretPositionToROM(
                motorCanId,
                MYACTUATOR_V4_INDEX_SINGLE_COMMAND
            );
        }
        else if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            MyActuator_Bionic_ZeroPositionSetting(motorCanId);
        }
        else
        {
            WebBridge_PublishSystemState(canReady, "Set origin failed. Unknown motor type.");
            return;
        }
    }

    void HandleWebMotorGoHome(const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] go_home" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Go home skipped. USB2CAN is offline.");
            return;
        }

        int motorNo = command.value("motor_no", -1);
        int motorCanId = command.value("motor_can_id", -1);

        std::cout << "motor_no " << motorNo
                << " motor_can_id " << motorCanId
                << " go to origin" << std::endl;

        if (motorNo <= 0 || motorCanId <= 0)
        {
            WebBridge_PublishSystemState(canReady, "Go home failed. Invalid motor.");
            return;
        }

        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(motorNo - 1, &motorState))
        {
            WebBridge_PublishSystemState(canReady, "Go home failed. Motor not found.");
            return;
        }

        if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            MyActuator_V4_AbsMultiPositionControl(motorCanId, 200, 0.0f, MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
        }
        else if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            MyActuator_Bionic_PositionControl(motorCanId, 2.0f, 200.0f, 0.0f);
        }
        else
        {
            WebBridge_PublishSystemState(canReady, "Go home failed. Unknown motor type.");
            return;
        }

        WebBridge_PublishSystemState(canReady, "Go home command sent.");
    }

    void HandleWebMotorControl(const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Motor control skipped. USB2CAN is offline.");
            return;
        }

        std::string mode = command.value("control_mode", "");
        int motorNo = command.value("motor_no", -1);
        float targetValue = command.value("target_value", 0.0f);
        float limitSpeed = command.value("limit_speed", 50.0f);
        float limitCurrent = command.value("limit_current", 2.0f);

        MyActuator_MotorState motorState;
        MyActuator_ControlMode controlMode = MYACTUATOR_CONTROL_MODE_NONE;

        if (mode == "position")
        {
            controlMode = MYACTUATOR_CONTROL_MODE_POSITION;
        }
        else if (mode == "speed")
        {
            controlMode = MYACTUATOR_CONTROL_MODE_SPEED;
        }
        else if (mode == "current")
        {
            controlMode = MYACTUATOR_CONTROL_MODE_CURRENT;
        }
        else
        {
            WebBridge_PublishSystemState(canReady, "Motor control failed. Unknown control mode.");
            return;
        }

        // if (motorNo <= 0 || motorCanId <= 0 ||
        //     !MyActuator_GetMotorState(motorNo - 1, &motorState))
        if (motorNo <= 0)
        {
            WebBridge_PublishSystemState(canReady, "Motor control failed. Invalid motor.");
            return;
        }

        bool ok = MyActuator_SetMotorControlCommand( motorNo - 1, controlMode, targetValue, limitSpeed, limitCurrent, limitCurrent );

        if (!ok)
        {
            WebBridge_PublishSystemState(canReady, "Motor control failed. Command rejected.");
            return;
        }

        WebBridge_PublishSystemState(canReady, "Motor control command updated.");
    }

    void HandleWebMotorStop( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        std::cout << "[WEB CMD] motor_stop" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(false, "Motor stop skipped. USB2CAN is offline.");
            return;
        }

        int motorNo = command.value("motor_no", -1);

        if (motorNo <= 0)
        {
            WebBridge_PublishSystemState(canReady, "Motor stop failed. Invalid motor.");
            return;
        }

        bool ok = MyActuator_SetMotorControlCommand(
            motorNo - 1,
            MYACTUATOR_CONTROL_MODE_STOP,
            0.0f,
            0.0f,
            0.0f,
            0.0f
        );

        if (!ok)
        {
            WebBridge_PublishSystemState(canReady, "Motor stop failed. Command rejected.");
            return;
        }

        WebBridge_PublishSystemState(canReady, "Motor stop command updated.");
    }

    void HandleWebMotorSetStallTime( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)
    {
        (void)motorRealtimeEnabled;

        std::cout << "[WEB CMD] set_motor_stall_time" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(
                false,
                "Set motor stall time skipped. USB2CAN is offline."
            );
            return;
        }

        const int motorNo = command.value("motor_no", -1);

        const int motorCanId = command.value("motor_can_id", -1);

        const float value = command.value("value", 0.0f);

        if (motorNo <= 0 || motorCanId <= 0 || value <= 0.0f)
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor stall time failed. Invalid value."
            );
            return;
        }

        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(motorNo - 1, &motorState))
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor stall time failed. Motor not found."
            );
            return;
        }

        if (motorState.can_id != motorCanId)
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor stall time failed. Motor information mismatch."
            );
            return;
        }

        if (motorState.motorType != MYACTUATOR_MOTOR_TYPE_V4)
        {
            // V4 motor only
            return;
        }

        constexpr int stallTimeParaIndex = 0x15;

        MyActuator_V4_WriteAdvancedParameter(
            motorCanId,
            stallTimeParaIndex,
            value,
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND
        );

        Sleep(20);

        MyActuator_V4_SaveAdvancedParameterToRom(
            motorCanId,
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND
        );

        Sleep(10);

        WebBridge_PublishSystemState(
            canReady,
            "Motor stall time command sent."
        );
    }

    void HandleWebMotorSetOverVoltage( const nlohmann::json& command, bool canReady, std::atomic<bool>& motorRealtimeEnabled)    
    {
        (void)motorRealtimeEnabled;

        std::cout << "[WEB CMD] set_motor_over_voltage" << std::endl;

        if (!canReady)
        {
            WebBridge_PublishSystemState(
                false,
                "Set motor over voltage skipped. USB2CAN is offline."
            );
            return;
        }

        const int motorNo = command.value("motor_no", -1);
        const int motorCanId = command.value("motor_can_id", -1);
        const float value = command.value("value", 0.0f);

        if (motorNo <= 0 || motorCanId <= 0 || value <= 0.0f)
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor over voltage failed. Invalid value."
            );
            return;
        }

        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(motorNo - 1, &motorState))
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor over voltage failed. Motor not found."
            );
            return;
        }

        if (motorState.can_id != motorCanId)
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor over voltage failed. Motor information mismatch."
            );
            return;
        }

        if (motorState.motorType != MYACTUATOR_MOTOR_TYPE_V4)
        {
            WebBridge_PublishSystemState(
                canReady,
                "Set motor over voltage failed. V4 motor only."
            );
            return;
        }

        constexpr int OverVoltageParaIndex = 0x13;

        MyActuator_V4_WriteAdvancedParameter(
            motorState.can_id,
            OverVoltageParaIndex,
            value,
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND
        );

        Sleep(20);

        MyActuator_V4_SaveAdvancedParameterToRom(
            motorCanId,
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND
        );

        Sleep(10);

        WebBridge_PublishSystemState(
            canReady,
            "Motor over voltage command sent."
        );
    }
}

bool WebBridge_Initialize()
{
    auto [major, minor, patch] = zmq::version();

    printf("==========================================\n");
    printf("ZeroMQ connected.\n");
    printf("Current version: %d.%d.%d\n", major, minor, patch);
    printf("==========================================\n");

    try
    {
        g_context = std::make_unique<zmq::context_t>(1);
        g_statePublisher = std::make_unique<zmq::socket_t>(*g_context, zmq::socket_type::pub);
        g_commandReceiver = std::make_unique<zmq::socket_t>(*g_context, zmq::socket_type::pull);

        g_statePublisher->bind("tcp://*:5556");
        printf("[C Control] ZMQ state publisher started. Port: 5556\n");

        g_commandReceiver->bind("tcp://*:5555");
        printf("[C Control] ZMQ command receiver started. Port: 5555\n");

        return true;
    }
    catch (const zmq::error_t& e)
    {
        printf("ZMQ Bind failed: %s\n", e.what());
        return false;
    }
}

void WebBridge_ProcessCommands(bool canReady, std::atomic<bool>& motorRealtimeEnabled)
{
    if (!g_commandReceiver)
    {
        return;
    }

    zmq::message_t message;

    while (g_commandReceiver->recv(message, zmq::recv_flags::dontwait))
    {
        try
        {
            std::string text(static_cast<char*>(message.data()), message.size());
            nlohmann::json packet = nlohmann::json::parse(text);
            nlohmann::json command = packet.contains("data") ? packet["data"] : packet;

            ProcessWebCommand(command, canReady, motorRealtimeEnabled);
        }
        catch (const std::exception& e)
        {
            std::cout << "[WEB CMD] parse/process error: " << e.what() << std::endl;
        }
    }
}

void WebBridge_PublishMotorScanState(bool canReady)
{
    if (!g_statePublisher)
    {
        return;
    }

    nlohmann::json connectedMotors = nlohmann::json::array();
    nlohmann::json motors = nlohmann::json::object();

    int count = MyActuator_GetDetectedMotorCount();
    int connectedNo = 1;

    for (int i = 0; i < count; i++)
    {
        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(i, &motorState))
        {
            continue;
        }

        const char* motorType = MotorTypeToString(motorState.motorType);

        if (!motorState.connected)
        {
            continue;
        }

        int motorNo = connectedNo++;
        std::string motorKey = std::to_string(motorNo);

        if (motorState.connected)
        {
            connectedMotors.push_back({
                {"no", motorNo},
                {"type", motorType},
                {"can_id", motorState.can_id}
            });
        }

        motors[motorKey] = {
            {"no", motorNo},
            {"type", motorType},
            {"can_id", motorState.can_id},
            {"pos", motorState.position_now},
            {"vel", motorState.velocity_now},
            {"cur", motorState.current_now},
            {"target_pos", motorState.position_target},
            {"target_vel", motorState.velocity_target},
            {"target_cur", motorState.current_target},
            {"status", motorState.connected ? "CONNECTED" : "DISCONNECTED"},
            {"error", motorState.error}
        };
    }

    nlohmann::json packet = {
        {"event", "motor_scan"},
        {"system", {
            {"zmq", "ONLINE"},
            {"can", canReady ? "ONLINE" : "OFFLINE"}
        }},
        {"connected_motors", connectedMotors},
        {"motors", motors},
        {"log", "Motor scan completed. detected=" + std::to_string(count)}
    };

    std::string text = packet.dump();

    {
        std::lock_guard<std::mutex> lock(g_publishMutex);
        g_statePublisher->send(zmq::buffer(text), zmq::send_flags::none);
    }

    // std::cout << "[ZMQ PUB] " << text << std::endl;
}

void WebBridge_PublishMotorRealtimeState(bool canReady)
{
    if (!g_statePublisher)
    {
        return;
    }

    nlohmann::json connectedMotors = nlohmann::json::array();
    nlohmann::json motors = nlohmann::json::object();

    int count = MyActuator_GetDetectedMotorCount();
    int connectedNo = 1;

    for (int i = 0; i < count; i++)
    {
        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(i, &motorState))
        {
            continue;
        }

        const char* motorType = MotorTypeToString(motorState.motorType);

        if (!motorState.connected)
        {
            continue;
        }

        int motorNo = connectedNo++;
        std::string motorKey = std::to_string(motorNo);

        if (motorState.connected)
        {
            connectedMotors.push_back({
                {"no", motorNo},
                {"type", motorType},
                {"can_id", motorState.can_id}
            });
        }

        motors[motorKey] = {
            {"no", motorNo},
            {"type", motorType},
            {"can_id", motorState.can_id},
            {"pos", motorState.position_now},
            {"vel", motorState.velocity_now},
            {"cur", motorState.current_now},
            {"target_pos", motorState.position_target},
            {"target_vel", motorState.velocity_target},
            {"target_cur", motorState.current_target},
            {"status", motorState.connected ? "CONNECTED" : "DISCONNECTED"},
            {"error", motorState.error}
        };
    }

    nlohmann::json packet = {
        {"system", {
            {"zmq", "ONLINE"},
            {"can", canReady ? "ONLINE" : "OFFLINE"}
        }},
        {"connected_motors", connectedMotors},
        {"motors", motors}
    };

    std::string text = packet.dump();
    {
        std::lock_guard<std::mutex> lock(g_publishMutex);
        g_statePublisher->send(zmq::buffer(text), zmq::send_flags::none);
    }
    
}

void WebBridge_PublishSystemState(bool canReady, const char* logMessage)
{
    if (!g_statePublisher)
    {
        return;
    }

    nlohmann::json packet = {
        {"system", {
            {"zmq", "ONLINE"},
            {"can", canReady ? "ONLINE" : "OFFLINE"}
        }}
    };

    if (logMessage != nullptr)
    {
        packet["log"] = logMessage;
    }

    std::string text = packet.dump();

    {
        std::lock_guard<std::mutex> lock(g_publishMutex);
        g_statePublisher->send(zmq::buffer(text), zmq::send_flags::none);
    }
    

    // std::cout << "[ZMQ PUB] " << text << std::endl;
}

void WebBridge_PublishSystemState(bool canReady, const char* logMessage, bool motorRealtimeEnabled)
{
    if (!g_statePublisher)
    {
        return;
    }

    nlohmann::json packet = {
        {"system", {
            {"zmq", "ONLINE"},
            {"can", canReady ? "ONLINE" : "OFFLINE"}
        }},
        {"motor_realtime_enabled", motorRealtimeEnabled}
    };

    if (logMessage != nullptr)
    {
        packet["log"] = logMessage;
    }

    std::string text = packet.dump();

    {
        std::lock_guard<std::mutex> lock(g_publishMutex);
        g_statePublisher->send(zmq::buffer(text), zmq::send_flags::none);
    }

    // std::cout << "[ZMQ PUB] " << text << std::endl;
}

void WebBridge_PublishMotorConnectionState(bool canReady)
{
    if (!g_statePublisher)
    {
        return;
    }

    nlohmann::json connectedMotors = nlohmann::json::array();
    nlohmann::json motors = nlohmann::json::object();

    int count = MyActuator_GetDetectedMotorCount();
    int connectedNo = 1;

    for (int i = 0; i < count; i++)
    {
        MyActuator_MotorState motorState;

        if (!MyActuator_GetMotorState(i, &motorState))
        {
            continue;
        }

        const char* motorType = MotorTypeToString(motorState.motorType);

        if (!motorState.connected)
        {
            continue;
        }

        int motorNo = connectedNo++;
        std::string motorKey = std::to_string(motorNo);

        if (motorState.connected)
        {
            connectedMotors.push_back({
                {"no", motorNo},
                {"type", motorType},
                {"can_id", motorState.can_id}
            });
        }

        motors[motorKey] = {
            {"no", motorNo},
            {"type", motorType},
            {"can_id", motorState.can_id},
            {"pos", motorState.position_now},
            {"vel", motorState.velocity_now},
            {"cur", motorState.current_now},
            {"target_pos", motorState.position_target},
            {"target_vel", motorState.velocity_target},
            {"target_cur", motorState.current_target},
            {"status", motorState.connected ? "CONNECTED" : "DISCONNECTED"},
            {"error", motorState.error}
        };
    }

    nlohmann::json packet = {
        {"system", {
            {"zmq", "ONLINE"},
            {"can", canReady ? "ONLINE" : "OFFLINE"}
        }},
        {"connected_motors", connectedMotors},
        {"motors", motors}
    };

    std::string text = packet.dump();
    {
        std::lock_guard<std::mutex> lock(g_publishMutex);
        g_statePublisher->send(zmq::buffer(text), zmq::send_flags::none);
    }
    
}

void WebBridge_Shutdown()
{
    g_commandReceiver.reset();
    g_statePublisher.reset();
    g_context.reset();
}

*/