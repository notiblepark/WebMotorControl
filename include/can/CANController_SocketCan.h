#pragma once

#include "can/SocketCanTransport.hpp"

enum
{
    INNO_CAN_SUCCESS = 0,
    INNO_CAN_INVALID_ARGUMENT = -1,
    INNO_CAN_NOT_INITIALIZED = -2,
    INNO_CAN_NOT_CONNECTED = -3,
    INNO_CAN_IO_ERROR = -4,
    INNO_CAN_TIMEOUT = -5
};

int INNOusb2can_Init(const char* interface_name);
void INNOusb2can_Close(void);
int INNOusb2can_IsConnected(void);

bool InitCanDevice(SocketCanTransport* handle);
bool TryOpenCan();


void INNOusb2can_ScanSerialNumber();
int INNOusb2can_GetDeviceCount();
char* INNOusb2can_GetSerialNumber(int index);
int INNOusb2can_GetHandle(int noDevice);
void INNOusb2can_CloseHandle(int index);
bool INNOusb2can_TryOpenFirstDevice();
bool INNOusb2can_IsOpenedDevicePresent();
void INNOusb2can_ResetOpenedDevice();
void INNOusb2can_SetTransferMode();

int INNOusb2can_SendCanMessage (can_msg* msg);
int INNOusb2can_RecvCanMessage (can_msg* msg);
int INNOusb2can_GetCanConfig(can_config* config);
int INNOusb2can_SetCanConfig(can_config* config);


