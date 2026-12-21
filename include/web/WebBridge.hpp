#pragma once

#include "AppContext.hpp"
#include "can/CanFrame.hpp"

#include <string>
#include <chrono>
#include <cstddef>
#include <mutex>

class WebBridge
{
public:
    explicit WebBridge(AppContext& context);

    WebBridge(const WebBridge&) = delete;
    WebBridge& operator=(const WebBridge&) = delete;

    void run();
    void stop();

    // CAN 수신 스레드가 정상 프레임을 전달
    void processReceivedCanMessage(const can_msg& message);

    void onCanMessageReceived();

private:
    enum class ModuleSequencePhase
    {
        Idle,

        SendTarget1,
        WaitAfterTarget1,

        SendTarget2,
        WaitAfterTarget2,

        WaitBeforeNextMotor,

        Stopping,
        Completed,
        Stopped,
        Error
    };

    struct ModuleSequenceState
    {
        bool running = false;
        bool stop_requested = false;

        ModuleSequencePhase phase = ModuleSequencePhase::Idle;

        // 현재 실행 중인 모터의 배열 인덱스
        std::size_t motor_index = 0;

        // 완료된 전체 반복 횟수
        int completed_repeats = 0;

        // 다음 상태로 진행할 시간
        std::chrono::steady_clock::time_point
            next_action_time{};

        // 브라우저에서 전달받아 검증한 명령
        MotorCommand command;
    };

    enum class OperationModeTransitionPhase
    {
        Idle,

        RequestStop,
        WaitForStopTransmission,
        ClearCommands,

        Complete,
        Error
    };
    
    struct OperationModeTransitionState
    {
        bool active = false;

        OperationModeTransitionPhase phase = OperationModeTransitionPhase::Idle;
        std::string target_mode;
        std::chrono::steady_clock::time_point next_action_time{};
        int stopped_motor_count = 0;
    };

    void processCommand(const MotorCommand& command);
    void processModuleSequence();
    void processOperationModeTransition();

    void pollMotorState();
    void updateMotorState();
    void monitorMotorConnection();

    void handleScanMotor(const MotorCommand& command);
    void handleRequestSystemState(const MotorCommand& command);
    void handleStartMotorRealtime(const MotorCommand& command);
    void handleStopMotorRealtime(const MotorCommand& command);
    void handleSelectMotor(const MotorCommand& command);
    void handleSetCanId(const MotorCommand& command);
    void handleSetOrigin(const MotorCommand& command);
    void handleGoHome(const MotorCommand& command);
    void handleMotorControl(const MotorCommand& command);
    void handleMotorStop(const MotorCommand& command);
    void handleSetMotorStallTime(const MotorCommand& command);
    void handleModuleSequenceStart(const MotorCommand& command);
    void handleModuleSequenceStop(const MotorCommand& command);
    void handleSetOperationMode(const MotorCommand& command);
    void setStateMessage(const std::string& event, const std::string& message);
    
    AppContext& context_;

    std::mutex module_sequence_mutex_;
    ModuleSequenceState module_sequence_;
    OperationModeTransitionState operation_mode_transition_;
};
