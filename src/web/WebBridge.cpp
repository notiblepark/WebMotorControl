

#include "web/WebBridge.hpp"
#include "motor/MotorController_MyActuator.h"

#include <chrono>
#include <iostream>
#include <utility>
#include <cmath>
#include <algorithm>
#include <set>
#include <cmath>


namespace
{
    std::string motorTypeToString(int motorType)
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
}

WebBridge::WebBridge(AppContext& context)
    : context_(context)
{
}

void WebBridge::run()
{
    using Clock = std::chrono::steady_clock;

    std::cout << "WebBridge thread started\n";

    auto lastPollingTime = Clock::now();
    auto lastConnectionCheckTime = Clock::now();

    while (context_.running.load())
    {
        MotorCommand command;
        bool hasCommand = false;

        {
            std::unique_lock<std::mutex> lock(context_.command_mutex);

            context_.command_cv.wait_for(
                lock,
                std::chrono::milliseconds{50},
                [this]
                {
                    return !context_.command_queue.empty() ||
                           !context_.running.load();
                });

            if (!context_.running.load())
            {
                break;
            }

            if (!context_.command_queue.empty())
            {
                command = std::move(context_.command_queue.front());

                context_.command_queue.pop();
                hasCommand = true;
            }
        }

        if (hasCommand)
        {
            processCommand(command);
        }

        processOperationModeTransition();
        processModuleSequence();

        const auto now = Clock::now();

        if (now - lastPollingTime >= std::chrono::milliseconds{200})
        {
            pollMotorState();
            lastPollingTime = now;
        }

        if (now - lastConnectionCheckTime >= std::chrono::seconds{1})
        {
            // Realtime 상태와 관계없이 연결만 확인
            monitorMotorConnection();

            lastConnectionCheckTime = now;
        }
    }

    std::cout << "WebBridge thread stopped\n";
}

void WebBridge::stop()
{
    context_.command_cv.notify_all();
}

void WebBridge::processReceivedCanMessage(const can_msg& message)
{
    (void)message;

    if (!context_.state.motor_realtime_enabled)
    {
        return;
    }

    // updateMotorState();
}

void WebBridge::onCanMessageReceived()
{
    bool realtimeEnabled = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        realtimeEnabled = context_.state.motor_realtime_enabled;
    }

    if (!realtimeEnabled)
    {
        return;
    }

    updateMotorState();
}

void WebBridge::processCommand(const MotorCommand& command)
{
    std::cout << "[WebBridge] command received: " << command.op << '\n';

    if (command.op == "scan_motor")
    {
        handleScanMotor(command);
    }
    else if (command.op == "request_system_state")
    {
        handleRequestSystemState(command);
    }
    else if (command.op == "start_motor_realtime")
    {
        handleStartMotorRealtime(command);
    }
    else if (command.op == "stop_motor_realtime")
    {
        handleStopMotorRealtime(command);
    }
    else if (command.op == "set_can_id")
    {
        handleSetCanId(command);
    }
    else if (command.op == "set_origin")
    {
        handleSetOrigin(command);
    }
    else if (command.op == "go_home")
    {
        handleGoHome(command);
    }
    else if (command.op == "set_motor_stall_time")
    {
        handleSetMotorStallTime(command);
    }
    else if (command.op == "motor_control")
    {
        handleMotorControl(command);
    }
    else if (command.op == "motor_stop")
    {
        handleMotorStop(command);
    }
    else if (command.op == "select_motor")
    {
        handleSelectMotor(command);
    }
    else if (command.op == "set_operation_mode")
    {
        handleSetOperationMode(command);
    }
    else if (command.op == "module_sequence_start")
    {
        handleModuleSequenceStart(command);
    }
    else if (command.op == "module_sequence_stop")
    {
        handleModuleSequenceStop(command);
    }
    else
    {
        setStateMessage("command_error", "Unsupported command: " + command.op);
    }
}

void WebBridge:: pollMotorState()
{
    bool canReady = false;
    bool realtimeEnabled = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
 
        realtimeEnabled = context_.state.motor_realtime_enabled;
    }

    if (!canReady || !realtimeEnabled)
    {
        return;
    }

    // const int count = MyActuator_GetDetectedMotorCount();
    const auto motors = MyActuator_GetMotorStateSnapshot();

    bool hasV4Motor = false;

    for (const MyActuator_MotorState& motorState :motors)
    {
        // MyActuator_MotorState motorState{};

        // if (!MyActuator_GetMotorState(index, &motorState))
        // {
        //     continue;
        // }

        if (!motorState.connected)
        {
            continue;
        }

        if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            hasV4Motor = true;
            continue;
        }

        if (motorState.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            MyActuator_Bionic_Query_ControlParameter(motorState.can_id, MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_LOCATION);
            std::this_thread::sleep_for(std::chrono::milliseconds{10});

            MyActuator_Bionic_Query_ControlParameter(motorState.can_id, MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_SPEED);
            std::this_thread::sleep_for(std::chrono::milliseconds{10});

            MyActuator_Bionic_Query_ControlParameter(motorState.can_id, MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_CURRENT);
            std::this_thread::sleep_for(std::chrono::milliseconds{10});
        }
    }

    if (hasV4Motor)
    {
        // V4 모터 전체에 Status2 요청
        MyActuator_V4_ReadMotorStatus2(0, MYACTUATOR_V4_INDEX_MULTI_COMMAND);

        std::this_thread::sleep_for(std::chrono::milliseconds{10});

        // V4 모터 전체에 위치 요청
        MyActuator_V4_ReadMultiEncoderPositionAngle(0, MYACTUATOR_V4_INDEX_MULTI_COMMAND);
    }

    // const bool connectionChanged = MyActuator_CheckMotorTimeouts(500);

    // if (connectionChanged)
    // {
    //     updateMotorState();

    //     setStateMessage("motor_connection_changed", "Motor connection state changed");
    // }
}

// void WebBridge::updateMotorState()
// {
//     const int motorCount = MyActuator_GetDetectedMotorCount();

//     std::vector<MotorState> motors;

//     if (motorCount > 0)
//     {
//         motors.reserve(static_cast<std::size_t>(motorCount));
//     }

//     for (int index = 0; index < motorCount; ++index)
//     {
//         MyActuator_MotorState source{};

//         if (!MyActuator_GetMotorState(index, &source))
//         {
//             continue;
//         }

//         MotorState destination;

//         destination.no = index + 1;
//         destination.can_id = source.can_id;
//         destination.type = motorTypeToString(source.motorType);

//         destination.status = source.connected  ? "ONLINE" : "DISCONNECTED";

//         destination.pos = source.position_now;
//         destination.vel = source.velocity_now;
//         destination.cur = source.current_now;

//         destination.target_pos = source.position_target;
//         destination.target_vel = source.velocity_target;
//         destination.target_cur = source.current_target;

//         destination.error = static_cast<int>(source.error);

//         motors.push_back(std::move(destination));
//     }

//     {
//         std::lock_guard<std::mutex> lock(context_.state_mutex);

//         context_.state.motors = std::move(motors);

//         if (!context_.state.motors.empty())
//         {
//             const MotorState& firstMotor = context_.state.motors.front();

//             context_.state.selected_motor_no = firstMotor.no;
//             context_.state.selected_motor_can_id = firstMotor.can_id;
//         }
//         else
//         {
//             context_.state.selected_motor_no = -1;
//             context_.state.selected_motor_can_id = -1;
//         }
//     }
// }

void WebBridge::updateMotorState()
{
    const auto snapshot = MyActuator_GetMotorStateSnapshot();

    std::vector<MotorState> motors;
    motors.reserve(snapshot.size());

    for (std::size_t index = 0; index < snapshot.size(); ++index)
    {
        const MyActuator_MotorState& source = snapshot[index];

        MotorState destination;

        destination.no = static_cast<int>(index) + 1;
        destination.can_id = source.can_id;
        destination.type = motorTypeToString(source.motorType);
        destination.status = source.connected  ? "ONLINE"  : "DISCONNECTED";

        destination.pos = source.position_now;
        destination.vel = source.velocity_now;
        destination.cur = source.current_now;

        destination.target_pos = source.position_target;
        destination.target_vel = source.velocity_target;
        destination.target_cur = source.current_target;

        destination.error = static_cast<int>(source.error);

        motors.push_back(std::move(destination));
    }

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        const int previousSelectedNo = context_.state.selected_motor_no;

        context_.state.motors = std::move(motors);

        const auto selectedIterator =
            std::find_if(
                context_.state.motors.begin(),
                context_.state.motors.end(),
                [previousSelectedNo](
                    const MotorState& motor)
                {
                    return motor.no ==
                        previousSelectedNo;
                });

        if (selectedIterator != context_.state.motors.end())
        {
            context_.state.selected_motor_no = selectedIterator->no;
            context_.state.selected_motor_can_id = selectedIterator->can_id;
        }
        else if (!context_.state.motors.empty())
        {
            const MotorState& firstMotor = context_.state.motors.front();

            context_.state.selected_motor_no = firstMotor.no;
            context_.state.selected_motor_can_id = firstMotor.can_id;
        }
        else
        {
            context_.state.selected_motor_no = -1;
            context_.state.selected_motor_can_id = -1;
        }
    }

    // {
    //     std::lock_guard<std::mutex> lock(context_.state_mutex);

    //     context_.state.motors = std::move(motors);

    //     if (!context_.state.motors.empty())
    //     {
    //         const MotorState& firstMotor = context_.state.motors.front();

    //         context_.state.selected_motor_no = firstMotor.no;
    //         context_.state.selected_motor_can_id = firstMotor.can_id;
    //     }
    //     else
    //     {
    //         context_.state.selected_motor_no = -1;
    //         context_.state.selected_motor_can_id = -1;
    //     }
    // }
}

void WebBridge::monitorMotorConnection()
{
    bool canReady = false;
    bool realtimeEnabled = false;

    {
        std::lock_guard<std::mutex> lock(
            context_.state_mutex);

        canReady = context_.state.can == "ONLINE";

        realtimeEnabled = context_.state.motor_realtime_enabled;
    }

    if (!canReady)
    {
        return;
    }

    // 이전 주기에 보낸 요청의 응답이 정상적으로 왔는지 먼저 확인
    const bool connectionChanged = MyActuator_CheckMotorTimeouts(1200);

    if (connectionChanged)
    {
        std::cout
            << "[MOTOR] Motor response timeout. "
            << "Starting automatic scan...\n";

        setStateMessage(
            "motor_disconnected",
            "Motor response timeout. Starting automatic scan.");

        MotorCommand scanCommand;
        scanCommand.op = "scan_motor";

        handleScanMotor(scanCommand);

        return;
    }

    // Realtime ON이면 pollMotorState()가 이미 상태 요청을 전송함
    if (realtimeEnabled)
    {
        return;
    }

    const auto motors = MyActuator_GetMotorStateSnapshot();

    bool hasV4Motor = false;

    for (const MyActuator_MotorState& motor :
         motors)
    {
        if (!motor.connected)
        {
            continue;
        }

        if (motor.motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            hasV4Motor = true;
        }
        else if (motor.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            MyActuator_Bionic_Query_ControlParameter(motor.can_id, MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_LOCATION);

            std::this_thread::sleep_for(std::chrono::milliseconds{10});
        }
    }

    if (hasV4Motor)
    {
        MyActuator_V4_ReadMotorStatus2(0, MYACTUATOR_V4_INDEX_MULTI_COMMAND);
    }
}

void WebBridge::handleScanMotor(const MotorCommand& command)
{
    (void)command;

    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";

        context_.state.motor_realtime_enabled = false;
        context_.state.event = "motor_scan_started";
        context_.state.log = "Motor scan started";
    }

    if (!canReady)
    {
        setStateMessage("motor_scan_error", "Motor scan skipped: CAN is offline");

        std::cerr << "[WebBridge] motor scan skipped: " << "CAN is offline\n";

        return;
    }

    std::cout << "[WebBridge] motor scan started\n";

    MyActuator_ScanMotor();

    // 마지막 응답이 도착할 시간을 확보합니다.
    std::this_thread::sleep_for(std::chrono::milliseconds{300});

    MyActuator_SortDetectedMotorListByCanId();
    MyActuator_DisplayMotorList();

    updateMotorState();

    const int motorCount = MyActuator_GetDetectedMotorCount();

    setStateMessage(
        "motor_scan",
        "Motor scan completed: " +
        std::to_string(motorCount) +
        " motor(s)");

    std::cout << "[WebBridge] motor scan completed: " << motorCount << " motor(s)\n";
}

void WebBridge::setStateMessage(const std::string& event, const std::string& message)
{
    std::lock_guard<std::mutex> lock(context_.state_mutex);

    context_.state.event = event;
    context_.state.log = message;
}

void WebBridge::handleRequestSystemState(const MotorCommand& command)
{
    (void)command;

    setStateMessage("system_state", "System state requested");

    std::cout << "[WebBridge] system state requested\n";
}

void WebBridge::handleStartMotorRealtime(const MotorCommand& command)
{
    (void)command;

    std::lock_guard<std::mutex> lock(context_.state_mutex);

    if (context_.state.can != "ONLINE")
    {
        context_.state.motor_realtime_enabled = false;
        context_.state.event = "realtime_error";
        context_.state.log = "Cannot start realtime monitoring: CAN is offline";

        std::cerr  << "[WebBridge] CAN is offline\n";

        return;
    }

    context_.state.motor_realtime_enabled = true;
    context_.state.event = "realtime_started";
    context_.state.log = "Realtime motor monitoring started";

    std::cout << "[WebBridge] realtime monitoring started\n";
}

void WebBridge::handleStopMotorRealtime(const MotorCommand& command)
{
    (void)command;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        context_.state.motor_realtime_enabled = false;
        context_.state.event = "realtime_stopped";
        context_.state.log = "Realtime motor monitoring stopped";
    }

    std::cout  << "[WebBridge] realtime monitoring stopped\n";
}

void WebBridge::handleSelectMotor(const MotorCommand& command)
{
    if (command.motor_no <= 0 || command.motor_can_id <= 0)
    {
        setStateMessage( "select_motor_error", "Invalid motor selection");

        return;
    }

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        context_.state.selected_motor_no =  command.motor_no;

        context_.state.selected_motor_can_id = command.motor_can_id;

        context_.state.event = "motor_selected";
        context_.state.log = "Motor selected: No=" +
                            std::to_string(command.motor_no) +
                            ", CAN ID=" +
                            std::to_string(command.motor_can_id);
    }

    std::cout  << "[WebBridge] selected motor: No=" << command.motor_no  << ", CAN ID="  << command.motor_can_id << '\n';
}

void WebBridge::handleMotorControl(const MotorCommand& command)
{
    bool canReady = false;
    std::string operationMode;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
        operationMode = context_.state.operation_mode;
    }

    if (operationMode != "individual")
    {
        setStateMessage(
            "motor_control_error",
            "Individual control rejected: "
            "operation mode is not individual");

        return;
    }

    if (!canReady)
    {
        setStateMessage("motor_control_error", "Motor control rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0)
    {
        setStateMessage("motor_control_error", "Motor control rejected: invalid motor number");

        return;
    }

    if (!std::isfinite(command.target_value) ||
        !std::isfinite(command.limit_speed) ||
        !std::isfinite(command.limit_current) ||
        command.limit_speed < 0.0 ||
        command.limit_current < 0.0)
    {
        setStateMessage( "motor_control_error", "Motor control rejected: invalid numeric value");

        return;
    }

    MyActuator_ControlMode controlMode = MYACTUATOR_CONTROL_MODE_NONE;

    if (command.control_mode == "position")
    {
        controlMode = MYACTUATOR_CONTROL_MODE_POSITION;
    }
    else if (command.control_mode == "speed")
    {
        controlMode = MYACTUATOR_CONTROL_MODE_SPEED;
    }
    else if (command.control_mode == "current")
    {
        controlMode = MYACTUATOR_CONTROL_MODE_CURRENT;
    }
    else
    {
        setStateMessage("motor_control_error", "Motor control rejected: unknown mode");

        return;
    }

    const int motorIndex = command.motor_no - 1;

    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage("motor_control_error", "Motor control rejected: motor not found");

        return;
    }

    const MyActuator_MotorState& motor = motors[static_cast<std::size_t>(motorIndex)];

    if (!motor.connected)
    {
        setStateMessage("motor_control_error", "Motor control rejected: motor is disconnected");

        return;
    }

    // 오래된 브라우저 상태로 다른 모터를 제어하는 것을 방지합니다.
    if (command.motor_can_id > 0 && command.motor_can_id != motor.can_id)
    {
        setStateMessage("motor_control_error", "Motor control rejected: CAN ID mismatch");

        return;
    }

    const bool accepted = MyActuator_SetMotorControlCommand(
            motorIndex,
            controlMode,
            static_cast<float>(
                command.target_value),
            static_cast<float>(
                command.limit_speed),
            static_cast<float>(
                command.limit_current),

            // 현재 API는 V4 속도 제어에서 maxTorque를 사용합니다.
            // 기존 구현과 동일하게 limit_current를 전달합니다.
            static_cast<float>(
                command.limit_current));

    if (!accepted)
    {
        setStateMessage("motor_control_error", "Motor control command was rejected");

        return;
    }

    updateMotorState();

    setStateMessage(
        "motor_control",
        "Motor command queued: No=" +
            std::to_string(command.motor_no) +
            ", CAN ID=" +
            std::to_string(motor.can_id) +
            ", mode=" +
            command.control_mode +
            ", target=" +
            std::to_string(command.target_value));

    std::cout
        << "[WebBridge] motor command queued"
        << " no=" << command.motor_no
        << " can_id=" << motor.can_id
        << " mode=" << command.control_mode
        << " target=" << command.target_value
        << '\n';
}

void WebBridge::handleMotorStop(const MotorCommand& command)
{
    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
    }

    if (!canReady)
    {
        setStateMessage("motor_stop_error", "Motor stop rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0)
    {
        setStateMessage("motor_stop_error", "Motor stop rejected: invalid motor number");

        return;
    }

    const int motorIndex = command.motor_no - 1;
    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage("motor_stop_error", "Motor stop rejected: motor not found");

        return;
    }

    const MyActuator_MotorState& motor = motors[static_cast<std::size_t>(motorIndex)];

    if (command.motor_can_id > 0 && command.motor_can_id != motor.can_id)
    {
        setStateMessage("motor_stop_error", "Motor stop rejected: CAN ID mismatch");

        return;
    }

    const bool accepted = MyActuator_SetMotorControlCommand(motorIndex,MYACTUATOR_CONTROL_MODE_STOP, 0.0f, 0.0f, 0.0f, 0.0f);

    if (!accepted)
    {
        setStateMessage("motor_stop_error", "Motor stop command was rejected");

        return;
    }

    updateMotorState();

    setStateMessage(
        "motor_stop",
        "Motor stop queued: No=" +
            std::to_string(command.motor_no) +
            ", CAN ID=" +
            std::to_string(motor.can_id));

    std::cout
        << "[WebBridge] motor stop queued"
        << " no=" << command.motor_no
        << " can_id=" << motor.can_id
        << '\n';
}

void WebBridge::handleSetCanId(const MotorCommand& command)
{
    std::cout << "[WebBridge] set_can_id\n";

    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
    }

    if (!canReady)
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0)
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: invalid motor number");

        return;
    }

    // 현재 모터 검색 및 수신 코드가 CAN ID 1~32를
    // 인식하도록 구성되어 있습니다.
    constexpr int minimumCanId = 1;
    constexpr int maximumCanId = 32;

    if (command.motor_can_id < minimumCanId ||
        command.motor_can_id > maximumCanId ||
        command.can_id_new < minimumCanId ||
        command.can_id_new > maximumCanId)
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: valid range is 1 to 32");

        return;
    }

    if (command.motor_can_id == command.can_id_new)
    {
        setStateMessage(
            "set_can_id_skipped",
            "Set CAN ID skipped: new ID is the same");

        return;
    }

    const int motorIndex = command.motor_no - 1;

    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: motor not found");

        return;
    }

    // const MyActuator_MotorState& selectedMotor = motors[static_cast<std::size_t>(motorIndex)];
    const MyActuator_MotorState selectedMotor = motors[static_cast<std::size_t>(motorIndex)];

    if (!selectedMotor.connected)
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: motor is disconnected");

        return;
    }

    // 웹에 표시된 CAN ID와 실제 모터 목록의 ID가
    // 일치하는지 확인합니다.
    if (selectedMotor.can_id != command.motor_can_id)
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: current CAN ID mismatch");

        return;
    }

    // 새 CAN ID를 이미 다른 모터가 사용 중인지 확인합니다.
    for (std::size_t index = 0; index < motors.size(); ++index)
    {
        if (index == static_cast<std::size_t>(motorIndex))
        {
            continue;
        }

        if (motors[index].can_id == command.can_id_new)
        {
            setStateMessage(
                "set_can_id_error",
                "Set CAN ID rejected: new CAN ID is already in use");

            return;
        }
    }

    // CAN ID 변경 중에는 실시간 상태 요청을 중지합니다.
    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        context_.state.motor_realtime_enabled = false;

        context_.state.event = "set_can_id_started";

        context_.state.log =
            "Changing CAN ID from " +
            std::to_string(
                command.motor_can_id) +
            " to " +
            std::to_string(
                command.can_id_new);
    }

    // Bionic 반복 제어 또는 대기 중인 제어 명령 중지
    MyActuator_ClearMotorControlCommand( motorIndex);

    if (selectedMotor.motorType == MYACTUATOR_MOTOR_TYPE_V4)
    {
        MyActuator_V4_WriteCANID( command.motor_can_id, command.can_id_new, MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
    }
    else if (selectedMotor.motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
    {
        MyActuator_Bionic_CANidSetting( command.motor_can_id, command.can_id_new);
    }
    else
    {
        setStateMessage(
            "set_can_id_error",
            "Set CAN ID rejected: unknown motor type");

        return;
    }

    // 모터가 CAN ID를 저장하고 적용할 시간을 확보합니다.
    std::this_thread::sleep_for(std::chrono::milliseconds{300});

    // 기존 목록을 초기화하고 새 CAN ID로 다시 검색합니다.
    MyActuator_ScanMotor();

    // 마지막 검색 응답이 도착할 시간을 확보합니다.
    std::this_thread::sleep_for(std::chrono::milliseconds{300});

    MyActuator_SortDetectedMotorListByCanId();
    MyActuator_DisplayMotorList();

    updateMotorState();

    // 새 CAN ID가 실제 스캔 결과에 나타났는지 확인합니다.
    const auto updatedMotors =
        MyActuator_GetMotorStateSnapshot();

    const auto result =
        std::find_if(
            updatedMotors.begin(),
            updatedMotors.end(),
            [&selectedMotor, &command](
                const MyActuator_MotorState& motor)
            {
                return motor.can_id ==
                           command.can_id_new &&
                       motor.motorType ==
                           selectedMotor.motorType &&
                       motor.connected;
            });

    if (result == updatedMotors.end())
    {
        setStateMessage(
            "set_can_id_error",
            "CAN ID change could not be verified");

        std::cerr
            << "[WebBridge] CAN ID change failed "
            << "or could not be verified\n";

        return;
    }

    setStateMessage(
        "set_can_id",
        "CAN ID changed from " +
            std::to_string(
                command.motor_can_id) +
            " to " +
            std::to_string(
                command.can_id_new));

    std::cout
        << "[WebBridge] CAN ID changed"
        << " old=" << command.motor_can_id
        << " new=" << command.can_id_new
        << '\n';
}

void WebBridge::handleSetOrigin(const MotorCommand& command)
{
    std::cout << "[WebBridge] set_origin\n";

    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
    }

    if (!canReady)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0 || command.motor_can_id <= 0)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: invalid motor");

        return;
    }

    const int motorIndex = command.motor_no - 1;

    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: motor not found");

        return;
    }

    // 이후 스냅샷이 변경돼도 안전하도록 값으로 복사합니다.
    const MyActuator_MotorState motor = motors[static_cast<std::size_t>(motorIndex)];

    if (!motor.connected)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: motor is disconnected");

        return;
    }

    // 오래된 웹 상태로 잘못된 모터에 명령하는 것을 방지합니다.
    if (motor.can_id != command.motor_can_id)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: CAN ID mismatch");

        return;
    }

    if (motor.motorType != MYACTUATOR_MOTOR_TYPE_V4 &&
            motor.motorType != MYACTUATOR_MOTOR_TYPE_BIONIC)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: unknown motor type");

        return;
    }

    setStateMessage(
        "set_origin_started",
        "Stopping motor before setting origin");

    // 원점을 설정하기 전에 모터에 정지 명령을 보냅니다.
    const bool stopAccepted =
        MyActuator_SetMotorControlCommand(
            motorIndex,
            MYACTUATOR_CONTROL_MODE_STOP,
            0.0f,
            0.0f,
            0.0f,
            0.0f);

    if (!stopAccepted)
    {
        setStateMessage(
            "set_origin_error",
            "Set origin rejected: failed to stop motor");

        return;
    }

    // 메인 루프의 다음 주기를 기다리지 않고
    // 정지 명령을 즉시 처리합니다.
    MyActuator_ProcessMotorControlCommands();

    std::this_thread::sleep_for(std::chrono::milliseconds{100});

    // Bionic의 반복 정지 명령을 포함한 제어 상태를 해제합니다.
    MyActuator_ClearMotorControlCommand(motorIndex);

    if (motor.motorType ==MYACTUATOR_MOTOR_TYPE_V4)
    {
        MyActuator_V4_WriteMultiEncoderOffsetPositionAsCurretPositionToROM(
            motor.can_id, 
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
    }
    else
    {
        MyActuator_Bionic_ZeroPositionSetting(motor.can_id);
    }

    std::cout
        << "[WebBridge] set origin command sent"
        << " no=" << command.motor_no
        << " can_id=" << motor.can_id
        << " type=" << motorTypeToString(
            motor.motorType)
        << '\n';

    // 모터가 원점 명령을 처리할 시간을 확보합니다.
    std::this_thread::sleep_for(std::chrono::milliseconds{300});

    // 변경된 위치값을 다시 요청합니다.
    if (motor.motorType == MYACTUATOR_MOTOR_TYPE_V4)
    {
        MyActuator_V4_ReadMultiEncoderPositionAngle(
            motor.can_id,
            MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
    }
    else
    {
        MyActuator_Bionic_Query_ControlParameter(
            motor.can_id,
            MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_LOCATION);
    }

    // CAN 수신 스레드가 응답을 처리할 시간을 확보합니다.
    std::this_thread::sleep_for(
        std::chrono::milliseconds{100});

    updateMotorState();

    setStateMessage(
        "set_origin",
        "Set origin command sent: No=" +
            std::to_string(command.motor_no) +
            ", CAN ID=" +
            std::to_string(motor.can_id));
}

void WebBridge::handleGoHome(const MotorCommand& command)
{
    std::cout << "[WebBridge] go_home\n";

    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
    }

    if (!canReady)
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0 || command.motor_can_id <= 0)
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: invalid motor");

        return;
    }

    const int motorIndex = command.motor_no - 1;

    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: motor not found");

        return;
    }

    const MyActuator_MotorState motor = motors[static_cast<std::size_t>(motorIndex)];

    if (!motor.connected)
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: motor is disconnected");

        return;
    }

    // 브라우저의 오래된 모터 목록으로 잘못된 모터에
    // 명령을 보내는 것을 방지합니다.
    if (motor.can_id != command.motor_can_id)
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: CAN ID mismatch");

        return;
    }

    if (motor.motorType != MYACTUATOR_MOTOR_TYPE_V4 &&
            motor.motorType != MYACTUATOR_MOTOR_TYPE_BIONIC)
    {
        setStateMessage(
            "go_home_error",
            "Go home rejected: unknown motor type");

        return;
    }

    constexpr float homePosition = 0.0f;
    constexpr float homeLimitSpeed = 200.0f;
    constexpr float homeLimitCurrent = 2.0f;
    constexpr float homeMaxTorque = 2.0f;

    const bool accepted = MyActuator_SetMotorControlCommand(
            motorIndex,
            MYACTUATOR_CONTROL_MODE_POSITION,
            homePosition,
            homeLimitSpeed,
            homeLimitCurrent,
            homeMaxTorque);

    if (!accepted)
    {
        setStateMessage(
            "go_home_error",
            "Go home command was rejected");

        return;
    }

    // 웹의 target_pos에 0이 바로 표시되도록 갱신합니다.
    updateMotorState();

    setStateMessage(
        "go_home",
        "Go home command queued: No=" +
            std::to_string(command.motor_no) +
            ", CAN ID=" +
            std::to_string(motor.can_id));

    std::cout
        << "[WebBridge] go home command queued"
        << " no=" << command.motor_no
        << " can_id=" << motor.can_id
        << " type="
        << motorTypeToString(motor.motorType)
        << " target=0"
        << " speed=" << homeLimitSpeed
        << " current=" << homeLimitCurrent
        << '\n';
}

void WebBridge::handleSetMotorStallTime(const MotorCommand& command)
{
    std::cout << "[WebBridge] set_motor_stall_time\n";

    bool canReady = false;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
    }

    if (!canReady)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: CAN is offline");

        return;
    }

    if (command.motor_no <= 0 || command.motor_can_id <= 0)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: invalid motor");

        return;
    }

    if (!std::isfinite(command.value) || command.value <= 0.0)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: invalid value");

        return;
    }

    const int motorIndex = command.motor_no - 1;

    const auto motors = MyActuator_GetMotorStateSnapshot();

    if (motorIndex < 0 || static_cast<std::size_t>(motorIndex) >= motors.size())
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: motor not found");

        return;
    }

    const MyActuator_MotorState motor = motors[static_cast<std::size_t>(motorIndex)];

    if (!motor.connected)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: motor is disconnected");

        return;
    }

    if (motor.can_id != command.motor_can_id)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: CAN ID mismatch");

        return;
    }

    if (motor.motorType != MYACTUATOR_MOTOR_TYPE_V4)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time is supported only for V4 motors");

        return;
    }

    setStateMessage(
        "set_motor_stall_time_started",
        "Stopping motor before writing stall time");

    // 설정값을 기록하기 전에 모터를 정지시킵니다.
    const bool stopAccepted =
        MyActuator_SetMotorControlCommand(
            motorIndex,
            MYACTUATOR_CONTROL_MODE_STOP,
            0.0f,
            0.0f,
            0.0f,
            0.0f);

    if (!stopAccepted)
    {
        setStateMessage(
            "set_motor_stall_time_error",
            "Set stall time rejected: failed to stop motor");

        return;
    }

    MyActuator_ProcessMotorControlCommands();

    std::this_thread::sleep_for(std::chrono::milliseconds{100});

    MyActuator_ClearMotorControlCommand(motorIndex);

    constexpr int stallTimeParameterIndex = 0x15;

    MyActuator_V4_WriteAdvancedParameter(
        motor.can_id,
        stallTimeParameterIndex,
        static_cast<float>(command.value),
        MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

    // RAM 파라미터 기록 처리 시간
    std::this_thread::sleep_for(std::chrono::milliseconds{20});

    MyActuator_V4_SaveAdvancedParameterToRom(motor.can_id, MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

    // ROM 저장 명령 처리 시간
    std::this_thread::sleep_for(std::chrono::milliseconds{10});

    setStateMessage(
        "set_motor_stall_time",
        "Stall time command sent: No=" +
            std::to_string(command.motor_no) +
            ", CAN ID=" +
            std::to_string(motor.can_id) +
            ", value=" +
            std::to_string(command.value));

    std::cout
        << "[WebBridge] stall time command sent"
        << " no=" << command.motor_no
        << " can_id=" << motor.can_id
        << " value=" << command.value
        << '\n';
}

void WebBridge::handleSetOperationMode(const MotorCommand& command)
{
    const std::string& requestedMode = command.operation_mode;

    if (requestedMode != "individual" && requestedMode != "module")
    {
        setStateMessage(
            "operation_mode_error",
            "Operation mode rejected: invalid mode");

        return;
    }

    if (operation_mode_transition_.active)
    {
        setStateMessage(
            "operation_mode_error",
            "Operation mode rejected: "
            "mode transition is already running");

        return;
    }

    std::string currentMode;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        currentMode = context_.state.operation_mode;
    }

    if (currentMode == requestedMode)
    {
        setStateMessage(
            "operation_mode_unchanged",
            "Operation mode is already " +
                requestedMode);

        return;
    }

    /*
     * 실행 중인 Module Sequence가 있다면
     * 즉시 중단을 요청합니다.
     */
    {
        std::lock_guard<std::mutex> lock(module_sequence_mutex_);

        if (module_sequence_.running)
        {
            module_sequence_.stop_requested = true;
        }
    }

    operation_mode_transition_.active = true;
    operation_mode_transition_.phase = OperationModeTransitionPhase::RequestStop;
    operation_mode_transition_.target_mode = requestedMode;
    operation_mode_transition_.stopped_motor_count = 0;
    operation_mode_transition_.next_action_time = std::chrono::steady_clock::now();

    /*
     * 전환 중에는 Individual과 Module 제어를
     * 모두 거부하도록 switching 상태로 변경합니다.
     */
    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        context_.state.operation_mode = "switching";
    }

    std::cout
        << "[Operation Mode] transition requested: "
        << currentMode
        << " -> "
        << requestedMode
        << '\n';

    setStateMessage(
        "operation_mode_switching",
        "Stopping motors before changing mode to " +
            requestedMode);
}

// void WebBridge::handleSetOperationMode(const MotorCommand& command)
// {
//     const std::string& requestedMode = command.operation_mode;

//     if (requestedMode != "individual" && requestedMode != "module")
//     {
//         setStateMessage(
//             "operation_mode_error",
//             "Operation mode rejected: invalid mode");

//         return;
//     }

//     std::string currentMode;

//     {
//         std::lock_guard<std::mutex> lock(context_.state_mutex);

//         currentMode = context_.state.operation_mode;
//     }

//     if (currentMode == requestedMode)
//     {
//         setStateMessage(
//             "operation_mode_unchanged",
//             "Operation mode is already " +
//                 requestedMode);

//         return;
//     }

//     /*
//      * Module Sequence 실행 중 Individual 모드로 변경하면
//      * 시퀀스에 중단을 요청합니다.
//      */
//     if (requestedMode == "individual")
//     {
//         std::lock_guard<std::mutex> lock(module_sequence_mutex_);

//         if (module_sequence_.running)
//         {
//             module_sequence_.stop_requested = true;
//         }
//     }

//     {
//         std::lock_guard<std::mutex> lock(context_.state_mutex);

//         context_.state.operation_mode = requestedMode;
//     }

//     std::cout
//         << "[Operation Mode] "
//         << currentMode
//         << " -> "
//         << requestedMode
//         << '\n';

//     setStateMessage(
//         "operation_mode_changed",
//         "Operation mode changed to " +
//             requestedMode);
// }

void WebBridge::handleModuleSequenceStart(const MotorCommand& command)
{
    bool canReady = false;
    std::string operationMode;

    {
        std::lock_guard<std::mutex> lock(context_.state_mutex);

        canReady = context_.state.can == "ONLINE";
        operationMode = context_.state.operation_mode;
    }

     /*
     * Module Sequence는 Module 모드에서만 허용합니다.
     */
    if (operationMode != "module")
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: "
            "operation mode is not module");

        return;
    }

    if (!canReady)
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: CAN is offline");

        return;
    }

    bool sequenceRunning = false;

    {
        std::lock_guard<std::mutex> lock(module_sequence_mutex_);

        sequenceRunning = module_sequence_.running;
    }

    if (sequenceRunning)
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: sequence is already running");

        return;
    }

    if (command.control_mode != "position")
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: unsupported control mode");

        return;
    }

    if (command.target_move_time_ms < 100)
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: invalid target move time");

        return;
    }

    if (command.next_motor_delay_ms < 0)
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: invalid next motor delay");

        return;
    }

    if (command.repeat_count < 1)
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: invalid repeat count");

        return;
    }

    if (command.module_motors.empty())
    {
        setStateMessage(
            "module_sequence_error",
            "Module sequence rejected: no motors selected");

        return;
    }

    const auto motorSnapshot = MyActuator_GetMotorStateSnapshot();

    std::set<int> usedOrders;
    std::set<int> usedCanIds;

    for (const ModuleMotorCommand& item : command.module_motors)
    {
        if (item.order < 1 || item.motor_no < 1 || item.motor_can_id < 1)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: invalid motor information");

            return;
        }

        if (!std::isfinite(item.target_1) ||
            !std::isfinite(item.target_2) ||
            !std::isfinite(item.limit_speed) ||
            !std::isfinite(item.limit_current) ||
            item.limit_speed <= 0.0 ||
            item.limit_current <= 0.0)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: invalid numeric value");

            return;
        }

        if (!usedOrders.insert(item.order).second)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: duplicate order");

            return;
        }

        if (!usedCanIds.insert(item.motor_can_id).second)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: duplicate CAN ID");

            return;
        }

        const int motorIndex = item.motor_no - 1;

        if (motorIndex < 0 ||
            static_cast<std::size_t>(motorIndex) >=
                motorSnapshot.size())
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: motor not found");

            return;
        }

        const auto& motor = motorSnapshot[static_cast<std::size_t>(motorIndex)];

        if (!motor.connected)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: motor is disconnected");

            return;
        }

        if (motor.can_id != item.motor_can_id)
        {
            setStateMessage(
                "module_sequence_error",
                "Module sequence rejected: CAN ID mismatch");

            return;
        }
    }

    MotorCommand preparedCommand = command;

    std::sort(
        preparedCommand.module_motors.begin(),
        preparedCommand.module_motors.end(),
        [](
            const ModuleMotorCommand& left,
            const ModuleMotorCommand& right)
        {
            return left.order < right.order;
        });

    std::cout
        << "[Module Sequence] command validated\n"
        << "  mode: "
        << preparedCommand.control_mode << '\n'
        << "  target move time: "
        << preparedCommand.target_move_time_ms << " ms\n"
        << "  next motor delay: "
        << preparedCommand.next_motor_delay_ms << " ms\n"
        << "  repeat count: "
        << preparedCommand.repeat_count << '\n';

    for (const ModuleMotorCommand& item : preparedCommand.module_motors)
    {
        std::cout
            << "  order=" << item.order
            << ", motor_no=" << item.motor_no
            << ", can_id=" << item.motor_can_id
            << ", target_1=" << item.target_1
            << ", target_2=" << item.target_2
            << ", speed=" << item.limit_speed
            << ", current=" << item.limit_current
            << '\n';
    }

    const std::size_t selectedMotorCount = preparedCommand.module_motors.size();
    {
        std::lock_guard<std::mutex> lock(module_sequence_mutex_);

        module_sequence_.command = std::move(preparedCommand);
        module_sequence_.motor_index = 0;
        module_sequence_.completed_repeats = 0;
        module_sequence_.stop_requested = false;
        module_sequence_.phase = ModuleSequencePhase::SendTarget1;
        module_sequence_.next_action_time = std::chrono::steady_clock::now();

        module_sequence_.running = true;
    }    

    setStateMessage(
        "module_sequence_ready",
        "Module sequence prepared: " +
            std::to_string(selectedMotorCount) +
            " motor(s)");            
}

void WebBridge::handleModuleSequenceStop(const MotorCommand& command)
{
    (void)command;

    bool stopAccepted = false;

    {
        std::lock_guard<std::mutex> lock(module_sequence_mutex_);

        if (module_sequence_.running && !module_sequence_.stop_requested)
        {
            module_sequence_.stop_requested = true;
            stopAccepted = true;
        }
    }

    if (!stopAccepted)
    {
        setStateMessage(
            "module_sequence_stop_ignored",
            "Module sequence is not running");

        return;
    }

    std::cout
        << "[Module Sequence] stop requested\n";

    setStateMessage(
        "module_sequence_stopping",
        "Stopping module sequence");
}

void WebBridge::processModuleSequence()
{
    using Clock = std::chrono::steady_clock;

    std::string event;
    std::string message;
    std::string logMessage;

    bool requestStopAll = false;
    bool clearAllCommands = false;

    {
        std::lock_guard<std::mutex> lock(module_sequence_mutex_);

        auto& sequence = module_sequence_;

        if (!sequence.running)
        {
            return;
        }

        if (sequence.stop_requested)
        {
            const auto now = Clock::now();

            if (sequence.phase != ModuleSequencePhase::Stopping)
            {
                /*
                * 실제 STOP 등록은 mutex를 해제한 뒤 실행합니다.
                */
                requestStopAll = true;

                sequence.phase = ModuleSequencePhase::Stopping;
                sequence.next_action_time = now + std::chrono::milliseconds{200};

                event = "module_sequence_stopping";
                message = "STOP requested. Waiting for CAN transmission";
                logMessage = "[Module Sequence] stopping";
            }
            else if (now < sequence.next_action_time)
            {
                return;
            }
            else
            {
                /*
                * STOP CAN 전송 대기 시간이 끝났습니다.
                * mutex 해제 후 기존 명령을 Clear합니다.
                */
                clearAllCommands = true;

                sequence.running = false;
                sequence.stop_requested = false;

                sequence.phase = ModuleSequencePhase::Stopped;

                sequence.motor_index = 0;
                sequence.completed_repeats = 0;

                event = "module_sequence_stopped";
                message = "Module sequence stopped";
                logMessage = "[Module Sequence] stopped";
            }
        }
        else if (sequence.command.module_motors.empty())
        {
            sequence.running = false;
            sequence.phase = ModuleSequencePhase::Error;

            event = "module_sequence_error";
            message = "Module sequence failed: empty motor list";

            logMessage = "[Module Sequence] error: empty motor list";
        }
        else if (sequence.motor_index >= sequence.command.module_motors.size())
        {
            sequence.running = false;
            sequence.phase = ModuleSequencePhase::Error;

            event = "module_sequence_error";
            message = "Module sequence failed: invalid motor index";

            logMessage = "[Module Sequence] error: invalid motor index";
        }
        else
        {
            const auto now = Clock::now();

            const ModuleMotorCommand& motor = sequence.command.module_motors[sequence.motor_index];

            switch (sequence.phase)
            {
                case ModuleSequencePhase::SendTarget1:
                {
                    /*
                     * 현재 단계에서는 실제 CAN 명령을 보내지 않습니다.
                     * 실행 예정 값만 로그로 출력합니다.
                     */
                    logMessage =
                        "[Module Sequence] Target 1"
                        " | repeat=" +
                        std::to_string(
                            sequence.completed_repeats + 1) +
                        "/" +
                        std::to_string(
                            sequence.command.repeat_count) +
                        " | order=" +
                        std::to_string(motor.order) +
                        " | motor_no=" +
                        std::to_string(motor.motor_no) +
                        " | can_id=" +
                        std::to_string(motor.motor_can_id) +
                        " | target=" +
                        std::to_string(motor.target_1);

                    event = "module_sequence_running";

                    message =
                        "Motor " +
                        std::to_string(motor.motor_no) +
                        " Target 1: " +
                        std::to_string(motor.target_1);

                    sequence.phase = ModuleSequencePhase::WaitAfterTarget1;
                    sequence.next_action_time = now + std::chrono::milliseconds(sequence.command.target_move_time_ms);

                    break;
                }

                case ModuleSequencePhase::WaitAfterTarget1:
                {
                    if (now < sequence.next_action_time)
                    {
                        return;
                    }

                    sequence.phase = ModuleSequencePhase::SendTarget2;

                    break;
                }

                case ModuleSequencePhase::SendTarget2:
                {
                    /*
                     * 현재 단계에서는 실제 CAN 명령을 보내지 않습니다.
                     */
                    logMessage =
                        "[Module Sequence] Target 2"
                        " | repeat=" +
                        std::to_string(
                            sequence.completed_repeats + 1) +
                        "/" +
                        std::to_string(
                            sequence.command.repeat_count) +
                        " | order=" +
                        std::to_string(motor.order) +
                        " | motor_no=" +
                        std::to_string(motor.motor_no) +
                        " | can_id=" +
                        std::to_string(motor.motor_can_id) +
                        " | target=" +
                        std::to_string(motor.target_2);

                    event = "module_sequence_running";

                    message =
                        "Motor " +
                        std::to_string(motor.motor_no) +
                        " Target 2: " +
                        std::to_string(motor.target_2);

                    sequence.phase = ModuleSequencePhase::WaitAfterTarget2;
                    sequence.next_action_time = now + std::chrono::milliseconds(sequence.command.target_move_time_ms);

                    break;
                }

                case ModuleSequencePhase::WaitAfterTarget2:
                {
                    if (now < sequence.next_action_time)
                    {
                        return;
                    }

                    const bool isLastMotor = sequence.motor_index + 1 >= sequence.command.module_motors.size();

                    if (!isLastMotor)
                    {
                        ++sequence.motor_index;

                        sequence.phase = ModuleSequencePhase::WaitBeforeNextMotor;
                        sequence.next_action_time = now + std::chrono::milliseconds(sequence.command.next_motor_delay_ms);

                        event = "module_sequence_waiting";
                        message = "Waiting before next motor";

                        break;
                    }

                    /*
                     * 현재 반복의 마지막 모터까지 완료했습니다.
                     */
                    ++sequence.completed_repeats;

                    const bool allRepeatsCompleted = sequence.completed_repeats >= sequence.command.repeat_count;

                    if (allRepeatsCompleted)
                    {
                        sequence.running = false;

                        sequence.phase = ModuleSequencePhase::Completed;

                        event = "module_sequence_completed";
                        message = "Module sequence completed";

                        logMessage = "[Module Sequence] completed";

                        break;
                    }

                    /*
                     * 다음 반복은 첫 번째 모터부터 시작합니다.
                     */
                    sequence.motor_index = 0;

                    sequence.phase = ModuleSequencePhase::WaitBeforeNextMotor;

                    sequence.next_action_time = now + std::chrono::milliseconds(sequence.command.next_motor_delay_ms);

                    event = "module_sequence_waiting";
                    message = "Waiting before next repeat";

                    break;
                }

                case ModuleSequencePhase::WaitBeforeNextMotor:
                {
                    if (now < sequence.next_action_time)
                    {
                        return;
                    }

                    sequence.phase = ModuleSequencePhase::SendTarget1;

                    break;
                }

                case ModuleSequencePhase::Stopping:
                case ModuleSequencePhase::Idle:
                case ModuleSequencePhase::Completed:
                case ModuleSequencePhase::Stopped:
                case ModuleSequencePhase::Error:
                default:
                {
                    sequence.running = false;
                    return;
                }
            }
        }
    }

    /*
     * module_sequence_mutex_를 해제한 후 로그와
     * SystemState를 갱신합니다.
     */
    if (requestStopAll)
    {
        const int stoppedMotorCount = MyActuator_RequestStopAllMotors();

        std::cout
            << "[Module Sequence] STOP requested for "
            << stoppedMotorCount
            << " motor(s)\n";
    }

    if (clearAllCommands)
    {
        const int clearedMotorCount = MyActuator_ClearAllMotorControlCommands();

        std::cout
            << "[Module Sequence] cleared commands for "
            << clearedMotorCount
            << " motor(s)\n";
    }
     
    if (!logMessage.empty())
    {
        std::cout << logMessage << '\n';
    }

    if (!event.empty())
    {
        setStateMessage(event, message);
    }
}

void WebBridge::processOperationModeTransition()
{
    using Clock = std::chrono::steady_clock;

    auto& transition = operation_mode_transition_;

    if (!transition.active)
    {
        return;
    }

    const auto now = Clock::now();

    switch (transition.phase)
    {
        case OperationModeTransitionPhase::RequestStop:
        {
            transition.stopped_motor_count = MyActuator_RequestStopAllMotors();
            transition.phase = OperationModeTransitionPhase::WaitForStopTransmission;

            /*
             * main 루프가 STOP 명령을 CAN으로
             * 전송할 시간을 확보합니다.
             */
            transition.next_action_time = now + std::chrono::milliseconds{200};

            std::cout
                << "[Operation Mode] STOP requested for "
                << transition.stopped_motor_count
                << " motor(s)\n";

            setStateMessage(
                "operation_mode_switching",
                "STOP requested for " +
                    std::to_string(
                        transition.stopped_motor_count) +
                    " motor(s)");

            break;
        }

        case OperationModeTransitionPhase::WaitForStopTransmission:
        {
            if (now < transition.next_action_time)
            {
                return;
            }

            transition.phase = OperationModeTransitionPhase::ClearCommands;

            break;
        }

        case OperationModeTransitionPhase::ClearCommands:
        {
            const int clearedMotorCount = MyActuator_ClearAllMotorControlCommands();

            std::cout
                << "[Operation Mode] cleared commands for "
                << clearedMotorCount
                << " motor(s)\n";

            transition.phase = OperationModeTransitionPhase::Complete;

            break;
        }

        case OperationModeTransitionPhase::Complete:
        {
            const std::string completedMode = transition.target_mode;

            {
                std::lock_guard<std::mutex> lock(context_.state_mutex);

                context_.state.operation_mode = completedMode;
            }

            transition.active = false;
            transition.phase = OperationModeTransitionPhase::Idle;
            transition.target_mode.clear();
            transition.stopped_motor_count = 0;

            std::cout
                << "[Operation Mode] transition completed: "
                << completedMode
                << '\n';

            setStateMessage(
                "operation_mode_changed",
                "Operation mode changed to " +
                    completedMode);

            break;
        }

        case OperationModeTransitionPhase::Error:
        {
            /*
             * 오류가 발생하면 가장 제한적인 상태인
             * switching을 유지하지 않고 Individual로
             * 복귀합니다. 명령은 이미 Clear된 상태여야 합니다.
             */
            {
                std::lock_guard<std::mutex> lock(context_.state_mutex);

                context_.state.operation_mode = "individual";
            }

            transition.active = false;

            transition.phase = OperationModeTransitionPhase::Idle;

            transition.target_mode.clear();
            transition.stopped_motor_count = 0;

            setStateMessage(
                "operation_mode_error",
                "Operation mode transition failed");

            break;
        }

        case OperationModeTransitionPhase::Idle:
        default:
        {
            transition.active = false;
            break;
        }
    }
}