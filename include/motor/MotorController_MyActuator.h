/**
  ******************************************************************************
  * @file    MotorController_MyActuator.h
  * @brief   This file contains all the function prototypes for
  *          the MotorController_MyActuator.cpp file
  ******************************************************************************
  * @attention
  *
  *
  ******************************************************************************
  */

#pragma once

#include "can/CANController_SocketCan.h"

#include <vector>

#define MYACTUATOR_V4_INDEX_SINGLE_COMMAND             0x01
#define MYACTUATOR_V4_INDEX_MULTI_COMMAND              0x02

#define MYACTUATOR_V4_CAN_ID_SINGLE_MOTOR_CMD          0x140
#define MYACTUATOR_V4_CAN_ID_MULTI_MOTOR_CMD           0x280
#define MYACTUATOR_V4_CAN_ID_CANID_SET_CMD             0x79
#define MYACTUATOR_V4_CAN_ID_MOTION_CONTROL_CMD        0x400
#define MYACTUATOR_V4_CAN_ID_MOTION_CONTROL_CMD_NEW    0x440

#define MYACTUATOR_V4_CMD_READ_PID_PARAMETER           0x30
#define MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_RAM      0x31
#define MYACTUATOR_V4_CMD_WRITE_PID_PARAMETER_ROM      0x32
#define MYACTUATOR_V4_CMD_READ_ACCELERATION            0x42
#define MYACTUATOR_V4_CMD_WRITE_ACCELERATION_RAM_ROM   0x43

#define MYACTUATOR_V4_CMD_READ_ENCODER_MULTI           0x60
#define MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_RAW       0x61
#define MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_OFFSET    0x62
#define MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET   0x63
#define MYACTUATOR_V4_CMD_WRITE_ENCODER_MULTI_OFFSET_WITH_CURRENT_POS     0x64
#define MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE          0x90

#define MYACTUATOR_V4_CMD_READ_ENCODER_MULTI_ANGLE     0x92
#define MYACTUATOR_V4_CMD_READ_ENCODER_SINGLE_ANGLE    0x94

#define MYACTUATOR_V4_CMD_READ_MOTOR_STATUS1_ERROR     0x9A
#define MYACTUATOR_V4_CMD_READ_MOTOR_STATUS2           0x9C
#define MYACTUATOR_V4_CMD_READ_MOTOR_STATUS3           0x9D

#define MYACTUATOR_V4_CMD_MOTOR_SHUTDOWN               0x80
#define MYACTUATOR_V4_CMD_MOTOR_STOP                   0x81

#define MYACTUATOR_V4_CMD_TORQUE_CONTROL               0xA1
#define MYACTUATOR_V4_CMD_SPEED_CONTROL                0xA2
#define MYACTUATOR_V4_CMD_ABS_POSITION_CONTROL         0xA4
#define MYACTUATOR_V4_CMD_SINGLE_POSITION_CONTROL      0xA6
#define MYACTUATOR_V4_CMD_INC_POSITION_CONTROL         0xA8
#define MYACTUATOR_V4_CMD_FORCE_CONTROL                0xA9

#define MYACTUATOR_V4_CMD_RW_ADVANCED_PARAMETER        0xC0
#define MYACTUATOR_V4_CMD_SAVE_ADVANCED_PARAMETER_TO_ROM      0xC1

#define MYACTUATOR_V4_CMD_SYSTEM_READ_OP_MODE          0x70
#define MYACTUATOR_V4_CMD_SYSTEM_RESET                 0x76
#define MYACTUATOR_V4_CMD_SYSTEM_BREAK_RELEASE         0x77
#define MYACTUATOR_V4_CMD_SYSTEM_BREAK_LOCK            0x78
#define MYACTUATOR_V4_CMD_SYSTEM_READ_RUNTIME          0xB1
#define MYACTUATOR_V4_CMD_SYSTEM_READ_SW_VERSION       0xB2
#define MYACTUATOR_V4_CMD_SET_COMMUNICATION_INTERRUPT_PROTECTION_TIME  0xB3
#define MYACTUATOR_V4_CMD_READ_MOTOR_MODEL             0xB5
#define MYACTUATOR_V4_CMD_SET_ACTIVE_REPLY             0xB6

#define MYACTUATOR_V4_CMD_FUNCTION_CONTROL             0x20

#define MYACTUATOR_V4_CMD_CANID_SET                    0x79
#define MYACTUATOR_V4_FLAG_CAN_ID_WRITE                0x00
#define MYACTUATOR_V4_FLAG_CAN_ID_READ                 0x01

#define MYACTUATOR_V4_CAN_ID_REPLY_CMD                 0x240
#define MYACTUATOR_V4_CAN_ID_REPLY_MOTION              0x500
#define MYACTUATOR_V4_CAN_ID_REPLY_MOTION_NEW          0x540

#define MYACTUATOR_V4_FUNCTION_INDEX_KP_CURRENT        0x01
#define MYACTUATOR_V4_FUNCTION_INDEX_KI_CURRENT        0x02
#define MYACTUATOR_V4_FUNCTION_INDEX_KP_SPEED          0x04
#define MYACTUATOR_V4_FUNCTION_INDEX_KI_SPEED          0x05
#define MYACTUATOR_V4_FUNCTION_INDEX_KP_POSITION       0x07
#define MYACTUATOR_V4_FUNCTION_INDEX_KI_POSITION       0x08
#define MYACTUATOR_V4_FUNCTION_INDEX_KD_POSITION       0x09

#define MYACTUATOR_V4_FUNCTION_INDEX_ACC_POS_PLANNING  0x00
#define MYACTUATOR_V4_FUNCTION_INDEX_DEC_POS_PLANNING  0x01
#define MYACTUATOR_V4_FUNCTION_INDEX_ACC_VEL_PLANNING  0x02
#define MYACTUATOR_V4_FUNCTION_INDEX_DEC_VEL_PLANNING  0x03

#define MYACTUATOR_V4_FUNCTION_INDEX_CLEAR_MULTI_TURN          0x01
#define MYACTUATOR_V4_FUNCTION_INDEX_ENABLE_CAN_FILTER         0x02
#define MYACTUATOR_V4_FUNCTION_INDEX_ENABLE_ERROR_TRANSMISSION 0x03
#define MYACTUATOR_V4_FUNCTION_INDEX_ENABLE_SAVE_MULTI_TURN    0x04
#define MYACTUATOR_V4_FUNCTION_INDEX_SET_CAN_ID                0x05
#define MYACTUATOR_V4_FUNCTION_INDEX_SET_POS_POSITIVE_MAX      0x06
#define MYACTUATOR_V4_FUNCTION_INDEX_SET_POS_NEGAITIVE_MAX     0x07

#define MYACTUATOR_V4_ERROR_INDEX_MOTOR_STALL                  0x0002
#define MYACTUATOR_V4_ERROR_INDEX_LOW_VOLTAGE                  0x0004
#define MYACTUATOR_V4_ERROR_INDEX_OVER_VOLTAGE                 0x0008
#define MYACTUATOR_V4_ERROR_INDEX_OVER_CURRENT                 0x0010
#define MYACTUATOR_V4_ERROR_INDEX_POWER_OVERRUN                0x0040
#define MYACTUATOR_V4_ERROR_INDEX_CALIB_PARA_WRITE_ERROR       0x0080
#define MYACTUATOR_V4_ERROR_INDEX_SPEEDING                     0x0100
#define MYACTUATOR_V4_ERROR_INDEX_COMPNENT_OVER_TEMPERATURE    0x0800
#define MYACTUATOR_V4_ERROR_INDEX_MOTOR_OVER_TEMPERATURE       0x1000
#define MYACTUATOR_V4_ERROR_INDEX_ENCODER_CALIB_ERROR          0x2000
#define MYACTUATOR_V4_ERROR_INDEX_ENCODER_DATA_ERROR           0x4000


#define MYACTUATOR_BIONIC_CAN_ID_SPECIAL_CMD            0x7FF   // ID for motor setting commands and motor query commands

#define MYACTUATOR_BIO_MOTOR_MODE_HYBRID_CONTROL                0x00
#define MYACTUATOR_BIO_MOTOR_MODE_POSITION_CONTROL              0x01
#define MYACTUATOR_BIO_MOTOR_MODE_SPEED_CONTROL                 0x02
#define MYACTUATOR_BIO_MOTOR_MODE_CURRENT_CONTROL               0x03
#define MYACTUATOR_BIO_MOTOR_MODE_QUERY_CONTROL_PARAMATER       0x07

#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_LOCATION         0x01
#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_SPEED            0x02
#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_CURRENT          0x03
#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_POWER            0x04
#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_ACC              0x05
#define MYACTUATOR_BIO_QUERY_CONTROL_PARAMATER_FLUX             0x06

#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_NO          0x00
#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_1      0x01
#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_2      0x02
#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_3      0x03
#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_4      0x04
#define MYACTUATOR_BIO_MOTOR_RETURN_MESSAGE_TYPE_5      0x05

#define MYACTUATOR_BIO_CMD_COMMUNICATION_MODE_AUTO      0x01
#define MYACTUATOR_BIO_CMD_COMMUNICATION_MODE_QNA       0x02
#define MYACTUATOR_BIO_CMD_ZERO_SETTING                 0x03
#define MYACTUATOR_BIO_CMD_ID_SETTING                   0x04
#define MYACTUATOR_BIO_CMD_ID_RESET                     0x05

#define MYACTUATOR_BIO_CMD_QUERY_COMMUNICATION_MODE     0x81
#define MYACTUATOR_BIO_CMD_QUERY_CAN_ID                 0x82

#define MYACTUATOR_MOTOR_TYPE_V4                        0x01
#define MYACTUATOR_MOTOR_TYPE_BIONIC                    0x02

#define MYACTUATOR_CAN_ID_TYPE_UNKNOWN                  0x00
#define MYACTUATOR_CAN_ID_TYPE_V4_REPLY_CMD             0x01
#define MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION          0x02
#define MYACTUATOR_CAN_ID_TYPE_V4_REPLY_MOTION_NEW      0x03
#define MYACTUATOR_CAN_ID_TYPE_BIONIC_MOTOR             0x04
#define MYACTUATOR_CAN_ID_TYPE_BIONIC_SPECIAL           0x05

typedef enum _MyActuator_ControlMode
{
    MYACTUATOR_CONTROL_MODE_NONE = 0,
    MYACTUATOR_CONTROL_MODE_POSITION,
    MYACTUATOR_CONTROL_MODE_SPEED,
    MYACTUATOR_CONTROL_MODE_CURRENT,
    MYACTUATOR_CONTROL_MODE_STOP
} MyActuator_ControlMode;

typedef struct _V4_pid_parameter
{
	float		kp_current;
    float		ki_current;
    float		kp_speed;
    float		ki_speed;
    float		kp_position;
    float		ki_position;
    float		kd_position;
}MyActuator_V4_PIDParameter;

typedef struct _V4_Acceleration_parameter
{
	unsigned int		acc_pos;
    unsigned int		dec_pos;
    unsigned int		acc_spd;
    unsigned int		dec_spd;

}MyActuator_V4_AccelerationParameter;

typedef struct _V4_Motor_Status_1_error
{
	char		    motor_temp;
    char		    MOS_temp;
    char		    brake_release_command;
    int             voltage;  
    int             error_flag;  
}MyActuator_V4_Motor_Status_1_error;

typedef struct _V4_Motor_Status_2
{
	char		    motor_temp;
    float		    torque;
    short int		speed;
    short int		angle;
}MyActuator_V4_Motor_Status_2;

typedef struct _V4_Motor_Status_3
{
	char		    motor_temp;
    float		    current_A_phase;
    float		    current_B_phase;
    float		    current_C_phase;
}MyActuator_V4_Motor_Status_3;

typedef struct _V4_Motor_parameter
{
    MyActuator_V4_PIDParameter pid;
    MyActuator_V4_AccelerationParameter acceleration;

    MyActuator_V4_Motor_Status_1_error status_1_err;
    MyActuator_V4_Motor_Status_2       status_2;
    MyActuator_V4_Motor_Status_3       status_3;

    int     can_id;
    float   position_multi_angle;
    float   position_single_angle;

    int     position_multi;
    int     position_multi_offset;
    int     position_multi_origin;

    int     position_single;
    int     position_single_offset;
    int     position_single_raw;
}MyActuator_V4_MotorParameter;

typedef struct _Motor_parameter
{
    MyActuator_ControlMode      control_mode;
    int     command_enabled;
    int     connected;
    int     motorType;
    int     can_id;

    float   position_target;
    float   velocity_target;
    float   current_target;

    float   limit_speed;
    float   limit_current;
    float   max_torque;

    float   position_now;
    float   velocity_now;
    float   current_now;

    unsigned int   error;
    uint64_t last_rx_ms;
    uint64_t last_command_tx_ms;
}MyActuator_MotorState;


std::vector<MyActuator_MotorState> MyActuator_GetMotorStateSnapshot();

void MyActuator_V4_ReadPIDParameter(int id, int functionIndex, int multiIndex= MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WritePIDParameterToRAM(int id, int functionIndex, float value, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WritePIDParameterToROM(int id, int functionIndex, float value, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadAcceleration(int id, int functionIndex, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteAccelerationToRAMROM(int id, int functionIndex, unsigned int value, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMultiEncoderPosition(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMultiEncoderOriginPosition(int id, int multiIndex);
void MyActuator_V4_ReadMultiEncoderOffsetPosition(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteMultiEncoderOffsetPositionToROM(int id, int value, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteMultiEncoderOffsetPositionAsCurretPositionToROM(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadSingleEncoderPosition(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMultiEncoderPositionAngle(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadSingleEncoderPositionAngle(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMotorStatus1andErrorFlag(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMotorStatus2(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMotorStatus3(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_MotorShutdown(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_MotorStop(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

void MyActuator_V4_TorqueControl(int id, float target_torque, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_SpeedControl(int id, int max_torque, int target_speed_rpm, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_AbsMultiPositionControl(int id, int limit_speed, float target_positon, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_AbsSinglePositionControl(int id, float target_positon, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_IncMultiPositionControl(int id, float target_positon, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_AbsMultiForcePositionControl(int id, float target_positon, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

void MyActuator_V4_ReadRunningMode(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteSystemReset(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteBreakRelease(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteBreakLock(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadSystemRuntime(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadSystemSWVersion(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteCommunicationIntrruptProtectionTime(int id, int time, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteCommunicationBaudrate(int id, int baudrate, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadMotorModel(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteActiveReplyFunction(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

void MyActuator_V4_WriteCANID(int id, int id_new, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_ReadCANID(int id, int id_new, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

void MyActuator_V4_ReadAdvancedParameter(int id, int paraIndex, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_WriteAdvancedParameter(int id, int paraIndex, float value, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);
void MyActuator_V4_SaveAdvancedParameterToRom(int id, int multiIndex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND);

// void MyActuator_WritePIDParameterToRAM(int id, int index, float value);
// void MyActuator_WritePIDParameterToROM(int id, int index, float value);
// void MyActuator_ReadAcceleration(int id, int index);
// void MyActuator_ReadAcceleration(int id, int index, unsigned int value);

void MyActuator_Bionic_ComunicationModeSetting(int id, int mode);
void MyActuator_Bionic_ZeroPositionSetting(int id);
void MyActuator_Bionic_CANidSetting(int id, int newid);
void MyActuator_Bionic_CANidReset();
void MyActuator_Bionic_Query_CANid();

void MyActuator_Bionic_PositionControl(int id, float limit_current, float limit_speed, float target_positon);
void MyActuator_Bionic_SpeedControl(int id, float limit_current, float target_speed);
void MyActuator_Bionic_CurrentControl(int id, float target_current);
void MyActuator_Bionic_Query_ControlParameter(int id, int parameter);

void MyActuator_ReceivedDataPrecess(can_msg* rxmessage);

void MyActuator_DisplayMotorParameter();
void MyActuator_DisplayMotorList();

void MyActuator_ScanMotor();
void MyActuator_SortDetectedMotorListByCanId();
int MyActuator_GetDetectedMotorCount();
bool MyActuator_GetMotorState(int index, MyActuator_MotorState* outState);
bool MyActuator_SetMotorControlCommand(int index, MyActuator_ControlMode controlMode, float targetValue, float limitSpeed, float limitCurrent, float maxTorque );
bool MyActuator_CheckMotorTimeouts(uint64_t timeoutMs);
bool MyActuator_SetMotorTargetPosition(int index, float targetPosition);
bool MyActuator_SetMotorTargetVelocity(int index, float targetVelocity);
bool MyActuator_SetMotorTargetCurrent(int index, float targetCurrent);
bool MyActuator_ClearMotorControlCommand(int index);
int MyActuator_RequestStopAllMotors();
int MyActuator_ClearAllMotorControlCommands();
void MyActuator_ProcessMotorControlCommands();

