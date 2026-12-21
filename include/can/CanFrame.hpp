#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

struct CanFrame
{
    std::uint32_t id{0};
    std::array<std::uint8_t, 8> data{};
    std::size_t length{0};
    bool extended{false};
    bool remoteRequest{false};
};

typedef struct _can_msg
{
	unsigned int		msg_id_type;
	unsigned int	    msg_id;         // message identifier
	unsigned int	    data_length;    //
	unsigned char	    Data[64];       // data array
	unsigned int	    RTR;
}can_msg;

typedef struct _can_config
{
  long          bitrate;
  unsigned long filterID;
	unsigned long filterMask;
	int           startupTransferMode;
	int           busOffRecovery;
}can_config;