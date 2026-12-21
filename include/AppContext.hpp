#pragma once

#include "motor/MotorType.hpp"
#include "crow.h"

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <queue>
#include <vector>

struct AppContext {
    SystemState state;
    std::mutex state_mutex;

    std::atomic<bool> running{true};

    std::mutex websocket_mutex;

    std::vector<crow::websocket::connection*>
        websocket_connections;

    std::mutex command_mutex;
    std::condition_variable command_cv;
    std::queue<MotorCommand> command_queue;
};