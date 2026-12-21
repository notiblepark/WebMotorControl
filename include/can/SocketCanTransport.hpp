#pragma once

#include "can/CanFrame.hpp"

#include <atomic>
#include <chrono>
#include <optional>
#include <string>

class SocketCanTransport
{
public:
    explicit SocketCanTransport(const std::string& interfaceName);
    ~SocketCanTransport();

    SocketCanTransport(const SocketCanTransport&) = delete;
    SocketCanTransport& operator=(const SocketCanTransport&) = delete;

    void send(const CanFrame& frame);
    std::optional<CanFrame> receive(std::chrono::milliseconds timeout);

    [[nodiscard]]
    bool isReady() const noexcept;
    bool checkDevicePresent() noexcept;

private:
    void markUnavailable() noexcept;

    int socketFd_{-1};
    std::atomic_bool isReady_{false};
    unsigned int interfaceIndex_{0};    
    std::string interfaceName_;
};
