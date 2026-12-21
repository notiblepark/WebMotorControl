#include "can/CANController_SocketCan.h"

#include <algorithm>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

namespace
{
    std::mutex handleMutex;

    std::shared_ptr<SocketCanTransport> canTransport;

    std::shared_ptr<SocketCanTransport> getTransport()
    {
        std::lock_guard<std::mutex> lock(handleMutex);

        return canTransport;
    }
}

int INNOusb2can_Init(const char* interfaceName)
{
    if (interfaceName == nullptr || interfaceName[0] == '\0')
    {
        return INNO_CAN_INVALID_ARGUMENT;
    }

    try
    {
        auto transport = std::make_shared<SocketCanTransport>(std::string{interfaceName});
        {
            std::lock_guard<std::mutex> lock(handleMutex);
            canTransport = std::move(transport);
        }

        return INNO_CAN_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "CAN initialization failed: "
            << error.what()
            << '\n';

        return INNO_CAN_IO_ERROR;
    }
    catch (...)
    {
        return INNO_CAN_IO_ERROR;
    }
}

void INNOusb2can_Close(void)
{
    std::lock_guard<std::mutex> lock(handleMutex);

    canTransport.reset();
}


int INNOusb2can_IsConnected(void)
{
    const auto transport =getTransport();

    if (!transport)
    {
        return 0;
    }

    return transport->isReady() && transport->checkDevicePresent();
}

int INNOusb2can_SendCanMessage (can_msg* msg)
{
    const auto transport = getTransport();

    if (!transport)
    {
        return INNO_CAN_NOT_INITIALIZED;
    }

    if (!transport->isReady() || !transport->checkDevicePresent())
    {
        return INNO_CAN_NOT_CONNECTED;
    }
    
    CanFrame frame;
    frame.id = msg->msg_id;
    frame.length = msg->data_length;
    frame.extended = msg->msg_id_type;
    frame.remoteRequest = msg->RTR;

    // std::copy_n(msg->Data, msg->data_length, frame.data.begin());

    for(int i=0; i<msg->data_length; i++ )
    {
        frame.data[i] = msg->Data[i];
    }
        
    try
    {
        transport->send(frame);

        return INNO_CAN_SUCCESS;
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "CAN transmission failed: "
            << error.what()
            << '\n';

        return INNO_CAN_IO_ERROR;
    }
    catch (...)
    {
        return INNO_CAN_IO_ERROR;
    }    

}

int INNOusb2can_RecvCanMessage (can_msg* msg)
{
    if (msg == nullptr)
    {
        return INNO_CAN_INVALID_ARGUMENT;
    }

    // 실패나 timeout 때 과거 데이터가 남지 않도록 초기화합니다.
    *msg = {};

    const auto transport = getTransport();

    if (!transport)
    {
        return INNO_CAN_NOT_INITIALIZED;
    }

    if (!transport->isReady() || !transport->checkDevicePresent())
    {
        return INNO_CAN_NOT_CONNECTED;
    }

    try
    {
        const auto frameRx = transport->receive(std::chrono::milliseconds{100});

        if (!frameRx.has_value())
        {
            return INNO_CAN_TIMEOUT;
        }

        if (frameRx->length > sizeof(msg->Data))
        {
            return INNO_CAN_IO_ERROR;
        }

        msg->msg_id = static_cast<unsigned int>(frameRx->id);
        msg->data_length = static_cast<unsigned int>(frameRx->length);
        msg->msg_id_type = frameRx->extended ? 1U : 0U;
        msg->RTR = frameRx->remoteRequest ? 1U : 0U;

        if (!frameRx->remoteRequest)
        {
            std::copy_n(frameRx->data.begin(), frameRx->length, msg->Data);
        }

        return INNO_CAN_SUCCESS;
    }
    catch (const std::system_error& error)
    {
        std::cerr
            << "CAN receive system error: "
            << error.what()
            << '\n';

        if (!transport->isReady() || !transport->checkDevicePresent())
        {
            return INNO_CAN_NOT_CONNECTED;
        }

        return INNO_CAN_IO_ERROR;
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "CAN receive error: "
            << error.what()
            << '\n';

        return INNO_CAN_IO_ERROR;
    }
    catch (...)
    {
        std::cerr
            << "Unknown CAN receive error\n";

        return INNO_CAN_IO_ERROR;
    }
}