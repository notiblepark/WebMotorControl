#include "can/SocketCanTransport.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>
#include <algorithm>
#include <poll.h>

#include <linux/can.h>
#include <linux/can/raw.h>

#include <net/if.h>

#include <sys/ioctl.h>
#include <sys/socket.h>

#include <unistd.h>

#include <cstdint>
#include <limits>
#include <mutex>

SocketCanTransport* canHandle = nullptr;

SocketCanTransport::SocketCanTransport(const std::string& interfaceName)
    : interfaceName_(interfaceName)
{
    socketFd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);

    if (socketFd_ < 0)
    {
        throw std::system_error(
            errno,
            std::generic_category(),
            "Failed to create CAN socket");
    }

    ifreq interfaceRequest{};

    std::strncpy(interfaceRequest.ifr_name, interfaceName.c_str(),IFNAMSIZ - 1);

    if (::ioctl(socketFd_, SIOCGIFINDEX, &interfaceRequest) < 0)
    {
        const int errorNumber = errno;
        ::close(socketFd_);
        socketFd_ = -1;

        throw std::system_error(
            errorNumber,
            std::generic_category(),
            "Failed to find CAN interface: " + interfaceName);
    }

    interfaceIndex_ = static_cast<unsigned int>(interfaceRequest.ifr_ifindex);

    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = interfaceRequest.ifr_ifindex;

    if (::bind(socketFd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0)
    {
        const int errorNumber = errno;
        ::close(socketFd_);
        socketFd_ = -1;

        throw std::system_error(
            errorNumber,
            std::generic_category(),
            "Failed to bind CAN interface: " + interfaceName);
    }
    
    isReady_.store(true, std::memory_order_release);
}

SocketCanTransport::~SocketCanTransport()
{
    isReady_.store(false, std::memory_order_release);

    if (socketFd_ >= 0)
    {
        ::close(socketFd_);
    }
}

void SocketCanTransport::send(const CanFrame& frame)
{
    if (frame.length > frame.data.size())
    {
        throw std::invalid_argument(
            "Classical CAN payload cannot exceed 8 bytes");
    }

    // 기존 소켓이 준비되어 있고 같은 CAN 인터페이스가
    // 여전히 존재하는지 확인합니다.
    if (!isReady() || !checkDevicePresent())
    {
        throw std::system_error(
            ENODEV,
            std::generic_category(),
            "CAN device is not available: " +
                interfaceName_);
    }

    can_frame nativeFrame{};

    if (frame.extended)
    {
        nativeFrame.can_id = (frame.id & CAN_EFF_MASK) | CAN_EFF_FLAG;
    }
    else
    {
        nativeFrame.can_id = frame.id & CAN_SFF_MASK;
    }

    if (frame.remoteRequest)
    {
        nativeFrame.can_id |= CAN_RTR_FLAG;
    }

    nativeFrame.len = static_cast<__u8>(frame.length);

    if (!frame.remoteRequest)
    {
        std::memcpy(nativeFrame.data, frame.data.data(), frame.length);
    }

    ssize_t bytesWritten = 0;

    do
    {
        bytesWritten = ::write(socketFd_, &nativeFrame, sizeof(nativeFrame));
    }
    while (bytesWritten < 0 && errno == EINTR);

    if (bytesWritten < 0)
    {
        const int errorNumber = errno;

        // 장치가 사라졌거나 인터페이스가 내려간 경우
        if (errorNumber == ENODEV ||
            errorNumber == ENETDOWN ||
            errorNumber == ENXIO ||
            errorNumber == ENETRESET ||
            errorNumber == EBADF)
        {
            markUnavailable();
        }

        throw std::system_error(
            errorNumber,
            std::generic_category(),
            "Failed to send CAN frame");
    }

    // CAN RAW 소켓은 정상 송신이면 can_frame 전체 크기를
    // 한 번에 기록해야 합니다.
    if (bytesWritten != static_cast<ssize_t>(sizeof(nativeFrame)))
    {
        throw std::runtime_error(
            "Incomplete CAN frame transmission");
    }
}

std::optional<CanFrame> SocketCanTransport::receive(std::chrono::milliseconds timeout)
{
    pollfd descriptor{};
    descriptor.fd = socketFd_;
    descriptor.events = POLLIN;

    const int timeoutMilliseconds = static_cast<int>(timeout.count());

    int pollResult = 0;

    do
    {
        pollResult = ::poll( &descriptor, 1, timeoutMilliseconds);
    }
    while (pollResult < 0 && errno == EINTR);

    if (pollResult == 0)
    {
        return std::nullopt;
    }

    if (pollResult < 0)
    {
        throw std::system_error(errno, std::generic_category(), "Failed while polling CAN socket");
    }

    if ((descriptor.revents & POLLIN) == 0)
    {
        throw std::runtime_error("CAN socket reported an unexpected event");
    }

    can_frame nativeFrame{};

    ssize_t bytesRead = 0;

    do
    {
        bytesRead = ::read( socketFd_, &nativeFrame, sizeof(nativeFrame));
    }
    while (bytesRead < 0 && errno == EINTR);

    if (bytesRead < 0)
    {
        const int errorNumber = errno;

        if (errorNumber == ENODEV ||
            errorNumber == ENETDOWN ||
            errorNumber == ENXIO)
        {
            markUnavailable();
        }

        throw std::system_error(
            errorNumber,
            std::generic_category(),
            "Failed to receive CAN frame");
    }

    if (bytesRead != sizeof(nativeFrame))
    {
        throw std::runtime_error("Received an incomplete CAN frame");
    }

    CanFrame frame;

    frame.extended = (nativeFrame.can_id & CAN_EFF_FLAG) != 0;

    frame.remoteRequest = (nativeFrame.can_id & CAN_RTR_FLAG) != 0;

    if (frame.extended)
    {
        frame.id = nativeFrame.can_id & CAN_EFF_MASK;
    }
    else
    {
        frame.id = nativeFrame.can_id & CAN_SFF_MASK;
    }

    frame.length = std::min<std::size_t>(nativeFrame.len, frame.data.size());

    if (!frame.remoteRequest)
    {
        std::memcpy(frame.data.data(), nativeFrame.data, frame.length);
    }

    return frame;
}

bool SocketCanTransport::checkDevicePresent() noexcept
{
    const unsigned int currentIndex = ::if_nametoindex(interfaceName_.c_str());

    const bool present = 
        currentIndex != 0 &&
        currentIndex == interfaceIndex_;

    if (!present)
    {
        markUnavailable();
    }

    return present;
}

bool SocketCanTransport::isReady() const noexcept
{
    return isReady_.load();
}

void SocketCanTransport::markUnavailable() noexcept
{
    isReady_.store(false);
}