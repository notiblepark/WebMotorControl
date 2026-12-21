#pragma once

#include <crow.h>
#include <cstdint>
#include <algorithm>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <string>

#include "AppContext.hpp"

class WebServer
{
public:
    explicit WebServer(std::uint16_t port, AppContext& context);

    void run();
    void stop();

private:
    void registerRoutes();
    void broadcast_state();

    crow::SimpleApp app_;
    std::uint16_t port_;
    AppContext& context_;
};