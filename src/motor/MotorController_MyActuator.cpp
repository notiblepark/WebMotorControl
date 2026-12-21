
#include "system.h"
#include "motor/MotorController_MyActuator.h"

#include <iostream>
#include <chrono>
#include <thread>
#include <mutex>
#include <vector>

#define MAX_MOTOR_LIST  32

void MyActuator_DisplayMotorList();
void MyActuator_MotorList_Reset();
void MyActuator_V4_ScanMotor();
void MyActuator_Bionic_ScanMotor();
static uint64_t MyActuator_NowMs();

void MyActuator_V4_RxProcessReadPIDParameter(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadAcceleration(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionMulti(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionMultiRaw(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionMultiOffset(can_msg* rxmessage);
void MyActuator_V4_RxProcessWritePosisionMultiOffsetWithCurrentPos(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionSingle(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionMultiAngle(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadPosisionSingleAngle(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadStatus1_error(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadStatus2(can_msg* rxmessage);
void MyActuator_V4_RxProcessReadStatus3(can_msg* rxmessage);
void MyActuator_V4_RxProcessMotorScanResponse(can_msg* rxmessage);

void MyActuator_Bionic_RxProcessMotorScanResponse(can_msg* rxmessage);
void MyActuator_Bionic_RxProcessMotorReturnMessage(can_msg* rxmessage);

namespace
{
    std::mutex motorListMutex;
}

// can_msg TxCanMessage;
can_msg RxCanMessage;

MyActuator_V4_MotorParameter myMotor;

MyActuator_V4_MotorParameter myMotorList[MAX_MOTOR_LIST];
MyActuator_MotorState   motorList[MAX_MOTOR_LIST];

int g_detectedMotorCount = 0;

std::vector<MyActuator_MotorState>MyActuator_GetMotorStateSnapshot()
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    return std::vector<MyActuator_MotorState>(motorList, motorList + g_detectedMotorCount);
}

static uint64_t MyActuator_NowMs()
{
    using namespace std::chrono;
    return duration_cast<milliseconds>(
        steady_clock::now().time_since_epoch()
    ).count();
}

void MyActuator_MotorList_Reset()
{
    for (int index = 0; index < MAX_MOTOR_LIST; ++index)
    {
        motorList[index].control_mode =
            MYACTUATOR_CONTROL_MODE_NONE;

        motorList[index].command_enabled = 0;

        motorList[index].connected = 0;
        motorList[index].motorType = 0;
        motorList[index].can_id = -1;

        motorList[index].position_now = 0.0f;
        motorList[index].velocity_now = 0.0f;
        motorList[index].current_now = 0.0f;

        motorList[index].position_target = 0.0f;
        motorList[index].velocity_target = 0.0f;
        motorList[index].current_target = 0.0f;

        motorList[index].limit_speed = 0.0f;
        motorList[index].limit_current = 0.0f;
        motorList[index].max_torque = 0.0f;

        motorList[index].error = 0;
        motorList[index].last_rx_ms = 0;

        // 필드를 추가했다면 같이 초기화합니다.
        // motorList[index].last_command_tx_ms = 0;
    }
}

void MyActuator_ScanMotor()
{
    // g_detectedMotorCount = 0;

    {
        std::lock_guard<std::mutex> lock(motorListMutex);

        g_detectedMotorCount = 0;
        MyActuator_MotorList_Reset();
    }

    MyActuator_V4_ScanMotor();
    std::this_thread::sleep_for(std::chrono::milliseconds{100});
    MyActuator_Bionic_ScanMotor();
    std::this_thread::sleep_for(std::chrono::milliseconds{100});
}

void MyActuator_V4_ScanMotor()
{
    MyActuator_V4_ReadMotorModel(0, MYACTUATOR_V4_INDEX_MULTI_COMMAND);
}

void MyActuator_SortDetectedMotorListByCanId()
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    for (int i = 0; i < g_detectedMotorCount - 1; ++i)
    {
        for (int j = i + 1;j < g_detectedMotorCount; ++j)
        {
            if (motorList[i].can_id > motorList[j].can_id)
            {
                const MyActuator_MotorState temp = motorList[i];

                motorList[i] = motorList[j];
                motorList[j] = temp;
            }
        }
    }
}

int MyActuator_GetDetectedMotorCount()
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    return g_detectedMotorCount;
}

bool MyActuator_GetMotorState(int index, MyActuator_MotorState* outState)
{
    if (outState == nullptr)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
    {
        return false;
    }

    *outState = motorList[index];

    return true;
}

bool MyActuator_SetMotorControlCommand(int index, MyActuator_ControlMode controlMode, float targetValue, float limitSpeed, float limitCurrent, float maxTorque)
{

    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
    {
        return false;
    }

    if (motorList[index].can_id <= 0)
    {
        return false;
    }

    if (!motorList[index].connected)
    {
        return false;
    }

    motorList[index].control_mode = controlMode;
    motorList[index].command_enabled = 1;

    motorList[index].limit_speed = limitSpeed;
    motorList[index].limit_current = limitCurrent;
    motorList[index].max_torque = maxTorque;

    if (controlMode == MYACTUATOR_CONTROL_MODE_POSITION)
    {
        motorList[index].position_target = targetValue;
    }
    else if (controlMode == MYACTUATOR_CONTROL_MODE_SPEED)
    {
        motorList[index].velocity_target = targetValue;
    }
    else if (controlMode == MYACTUATOR_CONTROL_MODE_CURRENT)
    {
        motorList[index].current_target = targetValue;
    }
    else if (controlMode == MYACTUATOR_CONTROL_MODE_STOP)
    {
        motorList[index].velocity_target = 0.0f;
        motorList[index].current_target = 0.0f;
    }
    else
    {
        motorList[index].command_enabled = 0;
        motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_NONE;
        return false;
    }

    return true;
}

bool MyActuator_SetMotorTargetPosition(int index, float targetPosition)
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
        return false;

    motorList[index].position_target = targetPosition;
    return true;
}

bool MyActuator_SetMotorTargetVelocity(int index, float targetVelocity)
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
        return false;

    motorList[index].velocity_target = targetVelocity;
    return true;
}

bool MyActuator_SetMotorTargetCurrent(int index, float targetCurrent)
{

    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
        return false;

    motorList[index].current_target = targetCurrent;
    return true;
}

bool  MyActuator_CheckMotorTimeouts(uint64_t timeoutMs)
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    bool changed = false;
    uint64_t now = MyActuator_NowMs();

    for (int i = 0; i < g_detectedMotorCount; i++)
    {
        if (motorList[i].can_id <= 0)
        {
            continue;
        }

        if (motorList[i].last_rx_ms == 0)
        {
            continue;
        }

        if ((now - motorList[i].last_rx_ms) > timeoutMs)
        {
            if (motorList[i].connected)
            {
                std::cout << "[MOTOR] CAN ID " << motorList[i].can_id
                          << " response timeout. Mark disconnected."
                          << std::endl;

                changed = true;
            }

            motorList[i].connected = 0;
            motorList[i].velocity_now = 0.0f;
            motorList[i].current_now = 0.0f;
        }
    }

    return changed;
}

bool MyActuator_ClearMotorControlCommand(int index)
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    if (index < 0 || index >= g_detectedMotorCount)
    {
        return false;
    }

    motorList[index].command_enabled = 0;

    motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_NONE;

    motorList[index].velocity_target = 0.0f;
    motorList[index].current_target = 0.0f;

    motorList[index].last_command_tx_ms = 0;

    return true;
}

int MyActuator_RequestStopAllMotors()
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    int stoppedMotorCount = 0;

    for (int index = 0; index < g_detectedMotorCount; ++index)
    {
        if (!motorList[index].connected)
        {
            continue;
        }

        if (motorList[index].can_id <= 0)
        {
            continue;
        }

        motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_STOP;
        motorList[index].command_enabled = 1;
        motorList[index].velocity_target = 0.0f;
        motorList[index].current_target = 0.0f;

        /*
         * BIONIC 모터가 다음 처리 주기에
         * STOP을 바로 전송할 수 있도록 초기화합니다.
         */
        motorList[index].last_command_tx_ms = 0;

        ++stoppedMotorCount;
    }

    return stoppedMotorCount;
}

int MyActuator_ClearAllMotorControlCommands()
{
    std::lock_guard<std::mutex> lock(motorListMutex);

    int clearedMotorCount = 0;

    for (int index = 0; index < g_detectedMotorCount; ++index)
    {
        /*
         * 연결 상태와 관계없이 기존 명령을 제거합니다.
         * USB-CAN 또는 모터가 재연결됐을 때 오래된 명령이
         * 다시 실행되는 것을 방지합니다.
         */
        motorList[index].command_enabled = 0;
        motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_NONE;
        motorList[index].velocity_target = 0.0f;
        motorList[index].current_target = 0.0f;

        /*
         * 화면에 오래된 목표 위치가 남지 않도록
         * 현재 위치를 목표 위치로 설정합니다.
         */
        motorList[index].position_target = motorList[index].position_now;
        motorList[index].last_command_tx_ms = 0;

        ++clearedMotorCount;
    }

    return clearedMotorCount;
}

void MyActuator_DisplayMotorList()
{
    printf("\n============================================================\n");
    printf("                 Detected Motor List\n");
    printf("============================================================\n");
    printf(" Total detected motors: %d\n\n", g_detectedMotorCount);

    if (g_detectedMotorCount <= 0)
    {
        printf(" No motor has been detected.\n");
        printf("============================================================\n\n");
        return;
    }

    printf(" Index | Connected | Type    | CAN ID | Error\n");
    printf("------------------------------------------------------------\n");

    for (int i = 0; i < g_detectedMotorCount; i++)
    {
        const char* motorTypeName = "Unknown";
        const char* motorConnected = "Connected";

        if (motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            motorTypeName = "V4";
        }
        else if (motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            motorTypeName = "Bionic";
        }

        printf(" %5d | %-9s | %-7s |   %3d  | 0x%08X\n",
               i,
               motorConnected, //motorList[i].connected,
               motorTypeName,
               motorList[i].can_id,
               motorList[i].error);
    }

    printf("============================================================\n\n");
}

int MyActuator_GetReceivedCANIDType(can_msg* rxmessage)
{
    if (rxmessage == nullptr)
    {
        return MYACTUATOR_CAN_ID_TYPE_UNKNOWN;
    }

    unsigned int canId = rxmessage->msg_id;

    if (canId == MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD)
    {
        return MYACTUATOR_CAN_ID_TYPE_BIONIC_SPECIAL;
    }

    if (canId >= 0x01 && canId <= MAX_MOTOR_LIST)
    {
        return MYACTUATOR_CAN_ID_TYPE_BIONIC_MOTOR;
    }

    if (canId >= MYACTUATOR_V4_CAN_ID_REPLY_MOTION_NEW &&
        canId <  MYACTUATOR_V4_CAN_ID_REPLY_MOTION_NEW + MAX_MOTOR_LIST)
    {
        return MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION_NEW;
    }

    if (canId >= MYACTUATOR_V4_CAN_ID_REPLY_MOTION &&
        canId <  MYACTUATOR_V4_CAN_ID_REPLY_MOTION + MAX_MOTOR_LIST)
    {
        return MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION;
    }

    if (canId >= MYACTUATOR_V4_CAN_ID_REPLY_CMD &&
        canId <  MYACTUATOR_V4_CAN_ID_REPLY_CMD + MAX_MOTOR_LIST)
    {
        return MYACTUATOR_CAN_ID_TYPE_V4_REPLY_CMD;
    }

    return MYACTUATOR_CAN_ID_TYPE_UNKNOWN;
}

int RPM2DPS(int rpm)
{
    return rpm * 6;
}

int DPS2RPM(int dps)
{
    return (int)(dps / 6);
}

void MyActuator_DisplayMotorParameter()
{
    printf("\n==================================================================\n");
    printf("           [Motor ID: 0x%03X] Detailed Status Report            \n", myMotor.can_id);
    printf("==================================================================\n");

    // 1. PID Parameters
    printf(" [1. PID Gain Settings]\n");
    printf("  - Current  | Kp: %-10.4f Ki: %-10.4f\n", myMotor.pid.kp_current, myMotor.pid.ki_current);
    printf("  - Speed    | Kp: %-10.4f Ki: %-10.4f\n", myMotor.pid.kp_speed,   myMotor.pid.ki_speed);
    printf("  - Position | Kp: %-10.4f Ki: %-10.4f Kd: %.4f\n", 
           myMotor.pid.kp_position, myMotor.pid.ki_position, myMotor.pid.kd_position);

    // 2. Acceleration Parameters
    printf("\n [2. Motion Limits]\n");
    printf("  - Position | Acc: %-8u Dec: %-8u\n", myMotor.acceleration.acc_pos, myMotor.acceleration.dec_pos);
    printf("  - Speed    | Acc: %-8u Dec: %-8u\n", myMotor.acceleration.acc_spd, myMotor.acceleration.dec_spd);

    // 3. Status 1 & Error (System Info)
    printf("\n [3. System Status & Error]\n");
    printf("  - Temperature | Motor: %d°C / MOS: %d°C\n", myMotor.status_1_err.motor_temp, myMotor.status_1_err.MOS_temp);
    printf("  - Voltage     | %d mV\n", myMotor.status_1_err.voltage);
    printf("  - Brake CMD   | %s\n", myMotor.status_1_err.brake_release_command ? "RELEASED" : "LOCKED");
    printf("  - Error Flag  | 0x%08X\n", myMotor.status_1_err.error_flag);

    // 4. Status 2 (Real-time Dynamics)
    printf("\n [4. Real-time Dynamics (Status 2)]\n");
    printf("  - Torque      | %.3f Nm\n", myMotor.status_2.torque);
    printf("  - Speed       | %d rpm\n", myMotor.status_2.speed);
    printf("  - Angle       | %d deg\n", myMotor.status_2.angle);

    // 5. Status 3 (Phase Currents)
    printf("\n [5. Phase Currents (Status 3)]\n");
    printf("  - Current (A) | %.3f A\n", myMotor.status_3.current_A_phase);
    printf("  - Current (B) | %.3f A\n", myMotor.status_3.current_B_phase);
    printf("  - Current (C) | %.3f A\n", myMotor.status_3.current_C_phase);

    // 6. Position Detailed Data
    printf("\n [6. Advanced Position Data]\n");
    printf("  - Float Angle | Multi: %-12.2f Single: %.2f\n", myMotor.position_multi_angle, myMotor.position_single_angle);
    printf("  - Multi-Turn  | Raw: %-12d Offset: %-10d Origin: %d\n", 
           myMotor.position_multi, myMotor.position_multi_offset, myMotor.position_multi_origin);
    printf("  - Single-Turn | Raw: %-12d Offset: %-10d Raw_Val: %d\n", 
           myMotor.position_single, myMotor.position_single_offset, myMotor.position_single_raw);

    printf("==================================================================\n\n");
}

void MyActuator_V4_ReadPIDParameter(int id, int functionIndex, int multiIndex)
{
    printf("MyActuator_ReadPIDParameter\n");

    can_msg TxCanMsg = {};

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_PID_PARAMETER;
    TxCanMsg.Data[1] = functionIndex;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
    
}

void MyActuator_V4_WritePIDParameterToRAM(int id, int functionIndex, float value, int multiIndex)
{
    msg_type_float  msg_float;
    can_msg TxCanMsg = {};

    MyActuator_V4_ReadPIDParameter(0,0);

    printf("MyActuator_WritePIDParameterToRAM\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    msg_float.value = value;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_RAM;
    TxCanMsg.Data[1] = functionIndex;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_float.arr[0];
    TxCanMsg.Data[5] = msg_float.arr[1];
    TxCanMsg.Data[6] = msg_float.arr[2];
    TxCanMsg.Data[7] = msg_float.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_WritePIDParameterToROM(int id, int functionIndex, float value, int multiIndex)
{
    msg_type_float  msg_float;
    can_msg TxCanMsg = {};

    printf("MyActuator_WritePIDParameterToRAM\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    msg_float.value = value;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_ROM;
    TxCanMsg.Data[1] = functionIndex;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_float.arr[0];
    TxCanMsg.Data[5] = msg_float.arr[1];
    TxCanMsg.Data[6] = msg_float.arr[2];
    TxCanMsg.Data[7] = msg_float.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadAcceleration(int id, int functionIndex, int multiIndex)
{
    can_msg TxCanMsg = {};

    printf("MyActuator_ReadAcceleration\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ACCELERATION;
    TxCanMsg.Data[1] = functionIndex;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_WriteAccelerationToRAMROM(int id, int functionIndex, unsigned int value, int multiIndex)
{
    msg_type_uint32 msg_uint32;
    can_msg TxCanMsg = {};
    
    printf("MyActuator_WriteAcceleration\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    msg_uint32.value = value;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_WRITE_ACCELERATION_RAM_ROM;
    TxCanMsg.Data[1] = functionIndex;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_uint32.arr[0];
    TxCanMsg.Data[5] = msg_uint32.arr[1];
    TxCanMsg.Data[6] = msg_uint32.arr[2];
    TxCanMsg.Data[7] = msg_uint32.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMultiEncoderPosition(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    printf("MyActuator_ReadMultiEncoderPosition\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_MULTI;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMultiEncoderOriginPosition(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    printf("MyActuator_ReadMultiEncoderOriginPosition\n");

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_RAW;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMultiEncoderOffsetPosition(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadMultiEncoderOffsetPosition" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_OFFSET;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_WriteMultiEncoderOffsetPositionToROM(int id, int value, int multiIndex)
{
    msg_type_int32 msg_int32;
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_WriteMultiEncoderOffsetPositionToROM" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;
   
    TxCanMsg.data_length = 8;

    msg_int32.value = value;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_int32.arr[0];
    TxCanMsg.Data[5] = msg_int32.arr[1];
    TxCanMsg.Data[6] = msg_int32.arr[2];
    TxCanMsg.Data[7] = msg_int32.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_WriteMultiEncoderOffsetPositionAsCurretPositionToROM(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_WriteMultiEncoderOffsetPositionAsCurretPositionToROM" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;
   
    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET_WITH_CURRENT_POS;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadSingleEncoderPosition(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadSingleEncoderPosition" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMultiEncoderPositionAngle(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    // std::cout << "MyActuator_ReadMultiEncoderPositionAngle" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_ANGLE;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}


void MyActuator_V4_ReadSingleEncoderPositionAngle(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadSingleEncoderPositionAngle" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE_ANGLE;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMotorStatus1andErrorFlag(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadMotorStatus1andErrorFlag" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_MOTOR_STATUS1_ERROR;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMotorStatus2(int id, int multiIndex)
{
    can_msg TxCanMsg = {};
    // std::cout << "MyActuator_ReadMotorStatus2" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_MOTOR_STATUS2;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadMotorStatus3(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadMotorStatus3" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_MOTOR_STATUS3;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_MotorShutdown(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_MotorShutdown" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_MOTOR_SHUTDOWN;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_MotorStop(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    // std::cout << "MyActuator_MotorStop" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_MOTOR_STOP;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

/*
  function name : MyActuator_TorqueControl 
  parameter 
    int id : motor can id (1-32)
    float target_torque : target current (unit : A)
*/
void MyActuator_V4_TorqueControl(int id, float target_torque, int multiIndex )
{
    msg_type_int16 msg_int16;
    can_msg TxCanMsg = {};

    // std::cout << "MyActuator_TorqueControl" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    msg_int16.value = (short int)(target_torque * 100.0f);  // data unit : 0.01A

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_TORQUE_CONTROL;
    TxCanMsg.Data[1] = 0x00;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_int16.arr[0];
    TxCanMsg.Data[5] = msg_int16.arr[1];
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

/*
  function name : MyActuator_TorqueControl 
  parameter 
    int id : motor can id (1-32)
    int max_torque : max torque (unit : %)
    int target_speed : target speed (unit : rpm)
*/
void MyActuator_V4_SpeedControl(int id, int max_torque, int target_speed_rpm, int multiIndex)
{
    msg_type_int32 msg_int32;
    can_msg TxCanMsg = {};

    // std::cout << "MyActuator_SpeedControl" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    msg_int32.value = RPM2DPS(target_speed_rpm)*100;  // data unit : 0.01 dps

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_SPEED_CONTROL;
    TxCanMsg.Data[1] = max_torque;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;
    TxCanMsg.Data[4] = msg_int32.arr[0];
    TxCanMsg.Data[5] = msg_int32.arr[1];
    TxCanMsg.Data[6] = msg_int32.arr[2];
    TxCanMsg.Data[7] = msg_int32.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

/*
  function name : MyActuator_AbsMultiPositionControl 
  parameter 
    int id : motor can id (1-32)
    int limit_speed : max speed (unit : %)
    int target_positon : target position (unit : rpm)
*/
void MyActuator_V4_AbsMultiPositionControl(int id, int limit_speed, float target_positon, int multiIndex)
{
    msg_type_int32 msg_int32;
    msg_type_uint16 msg_uint16;
    can_msg TxCanMsg = {};

    // std::cout << "MyActuator_AbsMultiPositionControl" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_ABS_POSITION_CONTROL;
    TxCanMsg.Data[1] = 0x00;

    msg_uint16.value = RPM2DPS(limit_speed);
    TxCanMsg.Data[2] = msg_uint16.arr[0];
    TxCanMsg.Data[3] = msg_uint16.arr[1];

    msg_int32.value = (int)(target_positon*100.0f);
    TxCanMsg.Data[4] = msg_int32.arr[0];
    TxCanMsg.Data[5] = msg_int32.arr[1];
    TxCanMsg.Data[6] = msg_int32.arr[2];
    TxCanMsg.Data[7] = msg_int32.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

/*
  function name : MyActuator_ReadRunningMode 
  parameter 
    int id : motor can id (1-32)
*/
void MyActuator_V4_ReadRunningMode(int id, int multiIndex)
{
    // msg_type_int32 msg_int32;
    // msg_type_uint16 msg_uint16;
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadRunningMode" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_SYSTEM_READ_OP_MODE;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;

    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}


/*
  function name : MyActuator_WriteSystemReset 
  parameter 
    int id : motor can id (1-32)
*/
void MyActuator_V4_WriteSystemReset(int id, int multiIndex)
{
    // msg_type_int32 msg_int32;
    // msg_type_uint16 msg_uint16;
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadRunningMode" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_SYSTEM_READ_OP_MODE;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;

    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

/*
  function name : MyActuator_WriteCANID 
  parameter 
    int id : motor can id (1-32)
    int id_new : 
*/
void MyActuator_V4_WriteCANID(int id, int id_new, int multiIndex )
{
    msg_type_int32 msg_int32;
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_WriteCANID" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD;  
        
    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_FUNCTION_CONTROL;
    TxCanMsg.Data[1] = MYACTUATOR_V4_FUNCTION_INDEX_SET_CAN_ID;

    TxCanMsg.Data[2] = 0;
    TxCanMsg.Data[3] = 0;

    msg_int32.value = id_new;

    TxCanMsg.Data[4] = msg_int32.arr[0];
    TxCanMsg.Data[5] = msg_int32.arr[1];
    TxCanMsg.Data[6] = msg_int32.arr[2];
    TxCanMsg.Data[7] = msg_int32.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadCANID(int id, int id_new, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_ReadCANID" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD; 

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_CANID_SET;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = MYACTUATOR_V4_FLAG_CAN_ID_READ;
    TxCanMsg.Data[3] = 0;

    TxCanMsg.Data[4] = 0;
    TxCanMsg.Data[5] = 0;
    TxCanMsg.Data[6] = 0;
    TxCanMsg.Data[7] = 0;

    INNOusb2can_SendCanMessage(&TxCanMsg);

}

void MyActuator_V4_ReadMotorModel(int id, int multiIndex)
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_V4_ReadMotorModel" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD; 

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_READ_MOTOR_MODEL;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;

    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_ReadAdvancedParameter(int id, int paraIndex, int multiIndex )
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_V4_ReadAdvancedParameter" << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD; 

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_RW_ADVANCED_PARAMETER;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = paraIndex;
    TxCanMsg.Data[3] = 01;

    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_WriteAdvancedParameter(int id, int paraIndex, float value, int multiIndex )
{
    can_msg TxCanMsg = {};
    msg_type_float  msg_float;

    std::cout << "MyActuator_V4_WriteAdvancedParameter" << "id / value : " << id << "/"  << value << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD; 

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_RW_ADVANCED_PARAMETER;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = paraIndex;
    TxCanMsg.Data[3] = 00;

    msg_float.value = value;

    TxCanMsg.Data[4] = msg_float.arr[0];
    TxCanMsg.Data[5] = msg_float.arr[1];
    TxCanMsg.Data[6] = msg_float.arr[2];
    TxCanMsg.Data[7] = msg_float.arr[3];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_V4_SaveAdvancedParameterToRom(int id, int multiIndex )
{
    can_msg TxCanMsg = {};

    std::cout << "MyActuator_V4_SaveAdvancedParameterToRom" << "id : "  << id << std::endl;

    if(multiIndex == MYACTUATOR_V4_INDEX_SINGLE_COMMAND)
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD + id;
    else
        TxCanMsg.msg_id = MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD; 

    TxCanMsg.data_length = 8;

    TxCanMsg.Data[0] = MYACTUATOR_V4_CMD_SAVE_ADVANCED_PARAMETER_TO_ROM;
    TxCanMsg.Data[1] = 0x00;

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x00;

    TxCanMsg.Data[4] = 0x00;
    TxCanMsg.Data[5] = 0x00;
    TxCanMsg.Data[6] = 0x00;
    TxCanMsg.Data[7] = 0x00;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_PositionControl(int id, float limit_current, float limit_speed, float target_positon)
{
    // std::cout << id << " MyActuator_Bio_PositionControl" << std::endl;

    uint64_t motor_mode;
    uint64_t position;
    uint64_t speed;
    uint64_t current;
    uint64_t rerurnMessageType;

    msg_type_uint64 msg_uint64;

    can_msg TxCanMsg = {};
    uint64_t txData = 0;

    TxCanMsg.msg_id = id;
    TxCanMsg.data_length = 8;

    motor_mode = MYACTUATOR_BIO_MOTOR_MODE_POSITION_CONTROL;
    position =  *reinterpret_cast<uint32_t*>(&target_positon);
    speed = (uint64_t)(limit_speed * 10.0);
    current = (uint64_t)(limit_current * 10.0);
    rerurnMessageType = MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_1;

    txData |= (motor_mode & 0x00000007) << 61;
    txData |= (position & 0xffffffff) << 29;
    txData |= (speed & 0x00007fff) << 14;
    txData |= (current & 0x00000fff) << 2;
    txData |= (rerurnMessageType & 0x00000003) ;

    msg_uint64.value = txData;

    TxCanMsg.Data[0] = msg_uint64.arr[7];
    TxCanMsg.Data[1] = msg_uint64.arr[6];
    TxCanMsg.Data[2] = msg_uint64.arr[5];
    TxCanMsg.Data[3] = msg_uint64.arr[4];
    TxCanMsg.Data[4] = msg_uint64.arr[3];
    TxCanMsg.Data[5] = msg_uint64.arr[2];
    TxCanMsg.Data[6] = msg_uint64.arr[1];
    TxCanMsg.Data[7] = msg_uint64.arr[0];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_SpeedControl(int id, float limit_current, float target_speed)
{
    // std::cout << "MyActuator_Bio_SpeedControl" << std::endl;
    uint8_t     motor_mode;
    uint16_t    current;
    uint8_t    rerurnMessageType;

    msg_type_float  msg_float;
    msg_type_uint16 msg_uint16;

    can_msg TxCanMsg = {};

    motor_mode = MYACTUATOR_BIO_MOTOR_MODE_SPEED_CONTROL;  
    current = (uint16_t)(limit_current * 10.0);
    rerurnMessageType = MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_1;

    TxCanMsg.msg_id = id;
    TxCanMsg.data_length = 7;

    TxCanMsg.Data[0] = ( motor_mode << 5 ) | rerurnMessageType;

    msg_float.value = target_speed;

    TxCanMsg.Data[1] = msg_float.arr[3];
    TxCanMsg.Data[2] = msg_float.arr[2];
    TxCanMsg.Data[3] = msg_float.arr[1];
    TxCanMsg.Data[4] = msg_float.arr[0];

    msg_uint16.value = current;

    TxCanMsg.Data[5] = msg_uint16.arr[1];
    TxCanMsg.Data[6] = msg_uint16.arr[0];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_CurrentControl(int id, float target_current)
{
    // std::cout << "MyActuator_Bio_CurrentControl" << std::endl;

    uint8_t     motor_mode;
    uint8_t     control_state;
    // int16_t     current;
    uint8_t     rerurnMessageType;

    msg_type_int16 msg_int16;

    can_msg TxCanMsg = {};

    motor_mode = MYACTUATOR_BIO_MOTOR_MODE_CURRENT_CONTROL;  
    control_state = 0x00;  // current control
    rerurnMessageType = MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_1;

    TxCanMsg.msg_id = id;
    TxCanMsg.data_length = 3;

    TxCanMsg.Data[0] = ( motor_mode << 5 ) |  ( control_state << 2 )  | rerurnMessageType;

    msg_int16.value = (int16_t)(target_current * 100.0);

    TxCanMsg.Data[1] = msg_int16.arr[1];
    TxCanMsg.Data[2] = msg_int16.arr[0];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_Query_ControlParameter(int id, int parameter)
{
    uint8_t     motor_mode;
    can_msg     TxCanMsg = {};

    motor_mode = MYACTUATOR_BIO_MOTOR_MODE_QUERY_CONTROL_PARAMATER;

    TxCanMsg.msg_id = id;
    TxCanMsg.data_length = 2;

    TxCanMsg.Data[0] = ( motor_mode << 5 );
    TxCanMsg.Data[1] = parameter;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_Query_CANid()
{
    can_msg TxCanMsg = {};

    TxCanMsg.msg_id = MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD;
    TxCanMsg.data_length = 4;

    TxCanMsg.Data[0] = 0xFF;
    TxCanMsg.Data[1] = 0xFF;
    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = 0x82;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_ComunicationModeSetting(int id, int mode)
{
    msg_type_int16 msg_int16;

    can_msg TxCanMsg = {};

    if( (mode != MYACTUATOR_BIO_CMD_COMMUNICATION_MODE_AUTO) && (mode != MYACTUATOR_BIO_CMD_COMMUNICATION_MODE_QNA) )
    {   
        return;
    }

    TxCanMsg.msg_id = MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD;
    TxCanMsg.data_length = 4;

    msg_int16.value = id;

    TxCanMsg.Data[0] = msg_int16.arr[1];
    TxCanMsg.Data[1] = msg_int16.arr[0];

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = mode;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_ZeroPositionSetting(int id)
{
    msg_type_int16 msg_int16;

    can_msg TxCanMsg = {};

    TxCanMsg.msg_id = MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD;
    TxCanMsg.data_length = 4;

    msg_int16.value = id;

    TxCanMsg.Data[0] = msg_int16.arr[1];
    TxCanMsg.Data[1] = msg_int16.arr[0];

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = MYACTUATOR_BIO_CMD_ZERO_SETTING;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_CANidSetting(int id, int newid)
{
    msg_type_int16 msg_int16;

    can_msg TxCanMsg = {};

    TxCanMsg.msg_id = MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD;
    TxCanMsg.data_length = 6;

    msg_int16.value = id;

    TxCanMsg.Data[0] = msg_int16.arr[1];
    TxCanMsg.Data[1] = msg_int16.arr[0];

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = MYACTUATOR_BIO_CMD_ID_SETTING;

    msg_int16.value = newid;

    TxCanMsg.Data[4] = msg_int16.arr[1];
    TxCanMsg.Data[5] = msg_int16.arr[0];

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_CANidReset()
{
    // msg_type_int16 msg_int16;

    can_msg TxCanMsg = {};

    TxCanMsg.msg_id = MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD;
    TxCanMsg.data_length = 6;

    TxCanMsg.Data[0] = 0x7F;
    TxCanMsg.Data[1] = 0x7F;

    TxCanMsg.Data[2] = 0x00;
    TxCanMsg.Data[3] = MYACTUATOR_BIO_CMD_ID_RESET;

    TxCanMsg.Data[4] = 0x7F;
    TxCanMsg.Data[5] = 0x7F;

    INNOusb2can_SendCanMessage(&TxCanMsg);
}

void MyActuator_Bionic_ScanMotor()
{
    MyActuator_Bionic_Query_CANid();
}


/* CAN data Receive Process Function */
void MyActuator_ReceivedDataPrecess(can_msg* rxmessage)
{
    unsigned char rxCmd;
    unsigned int rxCANid;
    // unsigned char rxFunctionIndex;
    int rxCanIdType;

    if (rxmessage == nullptr)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(motorListMutex);

    rxCanIdType = MyActuator_GetReceivedCANIDType(rxmessage);

    if (rxCanIdType == MYACTUATOR_CAN_ID_TYPE_V4_REPLY_CMD)
    {
        if(rxmessage->msg_id >= MYACTUATOR_V4_CAN_ID_REPLY_CMD)
        {
            rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
            rxCmd = rxmessage->Data[0];
            switch(rxCmd)
            {
                case MYACTUATOR_V4_CMD_READ_PID_PARAMETER:
                MyActuator_V4_RxProcessReadPIDParameter(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_RAM:
        
                break;

                case MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_ROM:
                break;

                case MYACTUATOR_V4_CMD_READ_ACCELERATION:
                MyActuator_V4_RxProcessReadAcceleration(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_WRITE_ACCELERATION_RAM_ROM:
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_MULTI:
                MyActuator_V4_RxProcessReadPosisionMulti(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_RAW:
                MyActuator_V4_RxProcessReadPosisionMultiRaw(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_OFFSET:
                MyActuator_V4_RxProcessReadPosisionMultiOffset(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET:
                break;

                case MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET_WITH_CURRENT_POS:
                MyActuator_V4_RxProcessWritePosisionMultiOffsetWithCurrentPos(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE:
                MyActuator_V4_RxProcessReadPosisionSingle(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_ANGLE:
                MyActuator_V4_RxProcessReadPosisionMultiAngle(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE_ANGLE:
                MyActuator_V4_RxProcessReadPosisionSingleAngle(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_MOTOR_STATUS1_ERROR:
                MyActuator_V4_RxProcessReadStatus1_error(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_MOTOR_STATUS2:
                MyActuator_V4_RxProcessReadStatus2(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_READ_MOTOR_STATUS3:
                MyActuator_V4_RxProcessReadStatus3(rxmessage);
                break;

                case MYACTUATOR_V4_CMD_MOTOR_SHUTDOWN:
                break;

                case MYACTUATOR_V4_CMD_MOTOR_STOP:
                break;

                case MYACTUATOR_V4_CMD_READ_MOTOR_MODEL:
                MyActuator_V4_RxProcessMotorScanResponse(rxmessage);

                break;

                default:
                break;

            }
        }
    }
   
    else if (rxCanIdType == MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION)
    {
        rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_MOTION;
    }
    else if (rxCanIdType == MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION_NEW)
    {
        rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_MOTION_NEW;
    }
    else if (rxCanIdType == MYACTUATOR_CAN_ID_TYPE_BIONIC_SPECIAL)
    {
        rxCANid = rxmessage->msg_id;
        rxCmd = 0;
        if(rxmessage->Data[0] == 0xFF  && rxmessage->Data[1] == 0xFF && rxmessage->Data[2] == 0x01 )
        {
            // CAN ID return RxProcess
            MyActuator_Bionic_RxProcessMotorScanResponse(rxmessage);
        }
    }
    else if (rxCanIdType == MYACTUATOR_CAN_ID_TYPE_BIONIC_MOTOR)
    {
        MyActuator_Bionic_RxProcessMotorReturnMessage(rxmessage);
    }
}

void MyActuator_ProcessMotorControlCommands()
{

    std::lock_guard<std::mutex> lock(motorListMutex);

    for (int i = 0; i < g_detectedMotorCount; i++)
    {
        if (!motorList[i].connected)
        {
            continue;
        }

        if (motorList[i].can_id <= 0)
        {
            continue;
        }

        if (!motorList[i].command_enabled)
        {
            continue;
        }

        int canId = motorList[i].can_id;

        if (motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            switch (motorList[i].control_mode)
            {
                case MYACTUATOR_CONTROL_MODE_POSITION:
                    MyActuator_V4_AbsMultiPositionControl(canId, 
                                                        (int)motorList[i].limit_speed,
                                                        motorList[i].position_target,
                                                        MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
                    break;

                case MYACTUATOR_CONTROL_MODE_SPEED:
                    MyActuator_V4_SpeedControl(canId, 
                                                (int)motorList[i].max_torque,
                                                (int)motorList[i].velocity_target,
                                                MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
                    break;

                case MYACTUATOR_CONTROL_MODE_CURRENT:
                    MyActuator_V4_TorqueControl(canId,
                                                motorList[i].current_target,
                                                MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
                    break;

                case MYACTUATOR_CONTROL_MODE_STOP:
                    // MyActuator_V4_MotorStop( canId, MYACTUATOR_V4_INDEX_SINGLE_COMMAND );
                    MyActuator_V4_TorqueControl(canId,
                                                0,
                                                MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

                    motorList[i].velocity_target = 0.0f;
                    motorList[i].current_target = 0.0f;
                    break;

                case MYACTUATOR_CONTROL_MODE_NONE:
                default:
                    break;
            }

            motorList[i].command_enabled = 0;
        }
        else if (motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
        {
            switch (motorList[i].control_mode)
            {
                case MYACTUATOR_CONTROL_MODE_POSITION:
                    MyActuator_Bionic_PositionControl(canId,
                                                    motorList[i].limit_current,
                                                    motorList[i].limit_speed,
                                                    motorList[i].position_target );
                    break;

                case MYACTUATOR_CONTROL_MODE_SPEED:
                    MyActuator_Bionic_SpeedControl(canId,
                                                motorList[i].limit_current,
                                                motorList[i].velocity_target );
                    break;

                case MYACTUATOR_CONTROL_MODE_CURRENT:
                    MyActuator_Bionic_CurrentControl( canId, motorList[i].current_target );
                    break;

                case MYACTUATOR_CONTROL_MODE_STOP: 
                    MyActuator_Bionic_CurrentControl(canId, 0.0f);

                    motorList[i].velocity_target = 0.0f;
                    motorList[i].current_target = 0.0f;
                    break;

                case MYACTUATOR_CONTROL_MODE_NONE:
                default:
                    break;
            }

            motorList[i].command_enabled = 1;
        }
    }
}

void MyActuator_V4_RxProcessReadPIDParameter(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;
    unsigned char rxFunctionIndex;
    msg_type_float msg_float;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    rxFunctionIndex = rxmessage->Data[1];

    msg_float.arr[0] = rxmessage->Data[4];
    msg_float.arr[1] = rxmessage->Data[5];
    msg_float.arr[2] = rxmessage->Data[6];
    msg_float.arr[3] = rxmessage->Data[7];

    switch(rxFunctionIndex)
    {
        case MYACTUATOR_V4_FUNCTION_INDEX_KP_CURRENT:
        myMotor.pid.kp_current = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KI_CURRENT:
        myMotor.pid.ki_current = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KP_SPEED:
        myMotor.pid.kp_speed = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KI_SPEED:
        myMotor.pid.ki_speed = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KP_POSITION:
        myMotor.pid.kp_position = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KI_POSITION:
        myMotor.pid.ki_position = msg_float.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_KD_POSITION:
        myMotor.pid.kd_position = msg_float.value;
        break;

        default:
        break;
    }

    printf("ID is %d  Func Index is %d Value is %2.2f \n",rxCANid, rxFunctionIndex,  msg_float.value );
}

void MyActuator_V4_RxProcessReadAcceleration(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;
    unsigned char rxFunctionIndex;
    msg_type_uint32 msg_uint32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    rxFunctionIndex = rxmessage->Data[1];

    msg_uint32.arr[0] = rxmessage->Data[4];
    msg_uint32.arr[1] = rxmessage->Data[5];
    msg_uint32.arr[2] = rxmessage->Data[6];
    msg_uint32.arr[3] = rxmessage->Data[7];

    switch(rxFunctionIndex)
    {
        case MYACTUATOR_V4_FUNCTION_INDEX_ACC_POS_PLANNING:
        myMotor.acceleration.acc_pos = msg_uint32.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_DEC_POS_PLANNING:
        myMotor.acceleration.dec_pos = msg_uint32.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_ACC_VEL_PLANNING:
        myMotor.acceleration.acc_spd = msg_uint32.value;
        break;

        case MYACTUATOR_V4_FUNCTION_INDEX_DEC_VEL_PLANNING:
        myMotor.acceleration.dec_spd = msg_uint32.value;
        break;

        default:
        break;
    }

    printf("ID is %d  Func Index is %d Value is %d \n",rxCANid, rxFunctionIndex,  msg_uint32.value );
}

void MyActuator_V4_RxProcessReadPosisionMulti(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    myMotor.position_multi = msg_int32.value;

    printf("ID is %d position Value is %d \n",rxCANid, myMotor.position_multi );
}

void MyActuator_V4_RxProcessReadPosisionMultiRaw(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    myMotor.position_multi_origin = msg_int32.value;

    printf("ID is %d  raw Value is %d \n",rxCANid, myMotor.position_multi );
}

void MyActuator_V4_RxProcessReadPosisionMultiOffset(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    myMotor.position_multi_offset = msg_int32.value;

    printf("ID is %d  offset Value is %d \n",rxCANid, myMotor.position_multi );
}

void MyActuator_V4_RxProcessWritePosisionMultiOffsetWithCurrentPos(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    myMotor.position_multi_offset = msg_int32.value;

    printf("ID is %d  offset Value is %d \n",rxCANid, myMotor.position_multi );
}

void MyActuator_V4_RxProcessReadPosisionSingle(can_msg* rxmessage)
{
    // unsigned char rxCmd; 
    unsigned char rxCANid;

    msg_type_int16 msg_int16;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int16.arr[0] = rxmessage->Data[2];
    msg_int16.arr[1] = rxmessage->Data[3];
    myMotor.position_single = msg_int16.value;

    msg_int16.arr[0] = rxmessage->Data[4];
    msg_int16.arr[1] = rxmessage->Data[5];
    myMotor.position_single_raw = msg_int16.value;

    msg_int16.arr[0] = rxmessage->Data[6];
    msg_int16.arr[1] = rxmessage->Data[7];
    myMotor.position_single_offset = msg_int16.value;

    printf("ID is %d  Value is %d %d %d \n",rxCANid, myMotor.position_single, myMotor.position_single_raw, myMotor.position_single_offset );
}

void MyActuator_V4_RxProcessReadPosisionMultiAngle(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;
    float positionDeg;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    positionDeg = (float)(msg_int32.value) / 100.0f;

    myMotor.position_multi_angle = positionDeg;

    for (int i = 0; i < g_detectedMotorCount; i++)
    {
        if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            motorList[i].position_now = positionDeg;
            motorList[i].connected = 1;
            motorList[i].last_rx_ms = MyActuator_NowMs();
            break;
        }
    }

    // printf("ID is %d  position_multi_angle is %f \n",rxCANid, myMotor.position_multi_angle );
}

void MyActuator_V4_RxProcessReadPosisionSingleAngle(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned int rxCANid;

    msg_type_int32 msg_int32;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;
    
    msg_int32.arr[0] = rxmessage->Data[4];
    msg_int32.arr[1] = rxmessage->Data[5];
    msg_int32.arr[2] = rxmessage->Data[6];
    msg_int32.arr[3] = rxmessage->Data[7];

    myMotor.position_single_angle = (float)msg_int32.value / 100.0f;

    // printf("ID is %d  position_single_angle is %f \n",rxCANid, myMotor.position_single_angle);
}

void MyActuator_V4_RxProcessReadStatus1_error(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    msg_type_int16 msg_int16;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;

    myMotor.can_id = rxCANid;

    myMotor.status_1_err.motor_temp = rxmessage->Data[1];
    myMotor.status_1_err.MOS_temp = rxmessage->Data[2];
    myMotor.status_1_err.brake_release_command = rxmessage->Data[3];
    
    msg_int16.arr[0] = rxmessage->Data[4];
    msg_int16.arr[1] = rxmessage->Data[5];

    myMotor.status_1_err.voltage = (float)msg_int16.value / 10.0f;

    msg_int16.arr[0] = rxmessage->Data[6];
    msg_int16.arr[1] = rxmessage->Data[7];

    myMotor.status_1_err.error_flag = msg_int16.value;
}

void MyActuator_V4_RxProcessReadStatus2(can_msg* rxmessage)
{
    // unsigned char rxCmd;
    unsigned char rxCANid;

    float   cur;
    int     spd;
    int     ang;

    msg_type_int16 msg_int16;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;

    myMotor.status_2.motor_temp = rxmessage->Data[1];

    msg_int16.arr[0] = rxmessage->Data[2];
    msg_int16.arr[1] = rxmessage->Data[3];
    cur = (float)msg_int16.value / 100.0f;
    myMotor.status_2.torque = cur;

    msg_int16.arr[0] = rxmessage->Data[4];
    msg_int16.arr[1] = rxmessage->Data[5];
    spd = msg_int16.value;
    myMotor.status_2.speed = DPS2RPM(spd);

    msg_int16.arr[0] = rxmessage->Data[6];
    msg_int16.arr[1] = rxmessage->Data[7];
    ang = msg_int16.value;
    myMotor.status_2.angle = ang;

    for (int i = 0; i < g_detectedMotorCount; i++)
    {
        if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_V4)
        {
            motorList[i].current_now = cur;
            motorList[i].velocity_now = (float)spd;
            motorList[i].connected = 1;
            motorList[i].last_rx_ms = MyActuator_NowMs();
            break;
        }
    }
}

void MyActuator_V4_RxProcessReadStatus3(can_msg* rxmessage)
{
    // unsigned char rxCmd; 
    unsigned char rxCANid;

    msg_type_int16 msg_int16;

    rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;

    myMotor.status_3.motor_temp = rxmessage->Data[1];

    msg_int16.arr[0] = rxmessage->Data[2];
    msg_int16.arr[1] = rxmessage->Data[3];
    myMotor.status_3.current_A_phase = (float)msg_int16.value / 100.0f;

    msg_int16.arr[0] = rxmessage->Data[4];
    msg_int16.arr[1] = rxmessage->Data[5];
    myMotor.status_3.current_B_phase = (float)msg_int16.value / 100.0f;

    msg_int16.arr[0] = rxmessage->Data[6];
    msg_int16.arr[1] = rxmessage->Data[7];
    myMotor.status_3.current_C_phase = (float)msg_int16.value / 100.0f;
}

void MyActuator_V4_RxProcessMotorScanResponse(can_msg* rxmessage)
{
    int rxCANid = rxmessage->msg_id - MYACTUATOR_V4_CAN_ID_REPLY_CMD;

    std::cout << "MyActuator_V4_RxPrecessReadMotorModel" << std::endl;
    std::cout << "Rx CAN ID : " << rxCANid << std::endl;

    if (rxCANid <= 0)
    {
        return;
    }

    if (g_detectedMotorCount >= MAX_MOTOR_LIST)
    {
        std::cout << "motorList is full" << std::endl;
        return;
    }

    int index = g_detectedMotorCount;

    motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_NONE;
    motorList[index].command_enabled = 0;

    motorList[index].connected = 1;
    motorList[index].motorType = MYACTUATOR_MOTOR_TYPE_V4;
    motorList[index].can_id = rxCANid;

    motorList[index].position_now = 0.0f;
    motorList[index].velocity_now = 0.0f;
    motorList[index].current_now = 0.0f;

    motorList[index].position_target = 0.0f;
    motorList[index].velocity_target = 0.0f;
    motorList[index].current_target = 0.0f;

    motorList[index].limit_speed = 0.0f;
    motorList[index].limit_current = 0.0f;
    motorList[index].max_torque = 0.0f;

    motorList[index].error = 0;

    motorList[index].last_rx_ms = MyActuator_NowMs();

    g_detectedMotorCount++;

    std::cout << "Motor added. index: " << index
              << ", CAN ID: " << rxCANid
              << ", total: " << g_detectedMotorCount
              << std::endl;
}

void MyActuator_Bionic_RxProcessMotorScanResponse(can_msg* rxmessage)
{
    msg_type_int16 msg_int16;

    msg_int16.arr[0] = rxmessage->Data[4];
    msg_int16.arr[1] = rxmessage->Data[3];

    int rxCANid = msg_int16.value;

    std::cout << "MyActuator_Bionic_RxProcessMotorScanResponse" << std::endl;
    std::cout << "Rx CAN ID : " << rxCANid << std::endl;

    if (rxCANid <= 0)
    {
        return;
    }

    if (g_detectedMotorCount >= MAX_MOTOR_LIST)
    {
        std::cout << "motorList is full" << std::endl;
        return;
    }

    int index = g_detectedMotorCount;

    motorList[index].control_mode = MYACTUATOR_CONTROL_MODE_NONE;
    motorList[index].command_enabled = 0;

    motorList[index].connected = 1;
    motorList[index].motorType = MYACTUATOR_MOTOR_TYPE_BIONIC;
    motorList[index].can_id = rxCANid;

    motorList[index].position_now = 0.0f;
    motorList[index].velocity_now = 0.0f;
    motorList[index].current_now = 0.0f;

    motorList[index].position_target = 0.0f;
    motorList[index].velocity_target = 0.0f;
    motorList[index].current_target = 0.0f;

    motorList[index].limit_speed = 0.0f;
    motorList[index].limit_current = 0.0f;
    motorList[index].max_torque = 0.0f;

    motorList[index].error = 0;

    motorList[index].last_rx_ms = MyActuator_NowMs();

    g_detectedMotorCount++;

    std::cout << "Motor added. index: " << index
              << ", CAN ID: " << rxCANid
              << ", total: " << g_detectedMotorCount
              << std::endl;
}

void MyActuator_Bionic_RxProcessMotorReturnMessage(can_msg* rxmessage)
{
    msg_type_uint16 msg_uint16;
    msg_type_float  msg_float;

    int rxCANid;
    int retMessageType;
    int retError;
    uint16_t PositionRaw;
    uint16_t SpeedRaw;
    uint16_t CurrentRaw;
    // uint8_t retTemperatureMotor;
    // uint8_t retTemperatureMOSFET;

    float   positionRad=0;
    float   SpeedRadPerSec=0;
    float   positionAngle=0;
    float   SpeedRPM=0;
    float   CurrnetAmp=0;
    
    rxCANid = rxmessage->msg_id;
    retMessageType = (rxmessage->Data[0] >> 5) & 0x07;
    retError = rxmessage->Data[0] & 0x1F;

    // std::cout << "MyActuator_Bionic_RxProcessMotorReturnMessage" << std::endl;
    // std::cout << "Rx CAN ID : " << rxCANid << std::endl;
    // std::cout << "Rx Return Message Type : " << retMessageType << std::endl;
    switch(retMessageType)
    {
        case MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_1 :

        msg_uint16.arr[0] = rxmessage->Data[2];
        msg_uint16.arr[1] = rxmessage->Data[1];

        PositionRaw = msg_uint16.value;
        positionRad = (static_cast<float>(PositionRaw) * 25.0f / 65535.0f) - 12.5f;
        positionAngle = positionRad * 180.f / 3.141952f; 

        SpeedRaw = (static_cast<uint16_t>(rxmessage->Data[3]) << 4) |
                    (static_cast<uint16_t>(rxmessage->Data[4]) >> 4);

        // std::cout << "retSpeedRaw 1 " << retSpeedRaw << std::endl;
        SpeedRadPerSec = -18.0f + static_cast<float>(SpeedRaw) * 36.0f / 4095.0f;
        SpeedRPM = SpeedRadPerSec * 60.0f / (2.0f * 3.141592f);        

        CurrentRaw = ((static_cast<uint16_t>(rxmessage->Data[4]) & 0x0F) << 8) |
                            static_cast<uint16_t>(rxmessage->Data[5]);

        CurrnetAmp = -60.0f + static_cast<float>(CurrentRaw) * 120.0f / 4095.0f;
                            
        if (rxCANid <= 0)
        {
            return;
        }

        for (int i = 0; i < g_detectedMotorCount; i++)
        {
            if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
            {
                // motorList[i].position_now = positionAngle;
                // motorList[i].velocity_now = SpeedRPM;
                // motorList[i].current_now = CurrnetAmp;
                
                motorList[i].error = retError;
                motorList[i].connected = 1;
                motorList[i].last_rx_ms = MyActuator_NowMs();
                break;
            }
        }        
        break;

        case MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_2 :
        break;

        case MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_3 :
        break;

        case MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_4 :
        break;        

        case MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_5 :
        if(rxmessage->Data[1] == 1)
        {
            msg_float.arr[0] = rxmessage->Data[5]; 
            msg_float.arr[1] = rxmessage->Data[4]; 
            msg_float.arr[2] = rxmessage->Data[3]; 
            msg_float.arr[3] = rxmessage->Data[2]; 
        
            // positionAngle = fmod(msg_float.value, 360.0f);
            positionAngle = msg_float.value;

            if (rxCANid <= 0)
            {
                return;
            }

            for (int i = 0; i < g_detectedMotorCount; i++)
            {
                if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
                {
                    motorList[i].position_now = positionAngle;
                    motorList[i].connected = 1;
                    motorList[i].last_rx_ms = MyActuator_NowMs();
                    break;
                }
            }
        }
        else if(rxmessage->Data[1] == 2)
        {
            msg_float.arr[0] = rxmessage->Data[5]; 
            msg_float.arr[1] = rxmessage->Data[4]; 
            msg_float.arr[2] = rxmessage->Data[3]; 
            msg_float.arr[3] = rxmessage->Data[2]; 
        
            SpeedRPM = msg_float.value;

            for (int i = 0; i < g_detectedMotorCount; i++)
            {
                if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
                {
                    motorList[i].velocity_now = SpeedRPM;
                    motorList[i].connected = 1;
                    motorList[i].last_rx_ms = MyActuator_NowMs();
                    break;
                }
            }
        }
        else if(rxmessage->Data[1] == 3)
        {
            msg_float.arr[0] = rxmessage->Data[5]; 
            msg_float.arr[1] = rxmessage->Data[4]; 
            msg_float.arr[2] = rxmessage->Data[3]; 
            msg_float.arr[3] = rxmessage->Data[2]; 

            CurrnetAmp = msg_float.value;
        
            

            for (int i = 0; i < g_detectedMotorCount; i++)
            {
                if (motorList[i].can_id == rxCANid && motorList[i].motorType == MYACTUATOR_MOTOR_TYPE_BIONIC)
                {
                    motorList[i].current_now = CurrnetAmp;
                    motorList[i].connected = 1;
                    motorList[i].last_rx_ms = MyActuator_NowMs();
                    break;
                }
            }
        }
        break;
    }
}
