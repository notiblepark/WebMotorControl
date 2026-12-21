#include "web/WebServer.hpp"

#include <iostream>
#include <utility>
#include <string>
#include <chrono>
#include <filesystem>

namespace 
{
    crow::json::wvalue make_state_json(AppContext& context)
    {
        std::lock_guard<std::mutex> lock(context.state_mutex);

        const SystemState& state = context.state;

        crow::json::wvalue result;

        result["system"]["server"] = state.server;
        result["system"]["can"] = state.can;

        result["event"] = state.event;
        result["log"] = state.log;

        result["operation_mode"] = state.operation_mode;
        result["selected_motor_no"] = state.selected_motor_no;
        result["selected_motor_can_id"] = state.selected_motor_can_id;
        result["motor_realtime_enabled"] = state.motor_realtime_enabled;

        std::vector<crow::json::wvalue> connected_motors;
        crow::json::wvalue::object motors;

        for (const MotorState& motor : state.motors) 
        {
            crow::json::wvalue connected_item;

            connected_item["no"] = motor.no;
            connected_item["can_id"] = motor.can_id;
            connected_item["type"] = motor.type;
            connected_item["status"] = motor.status;

            connected_motors.emplace_back(std::move(connected_item));

            crow::json::wvalue motor_item;

            motor_item["no"] = motor.no;
            motor_item["can_id"] = motor.can_id;
            motor_item["type"] = motor.type;
            motor_item["status"] = motor.status;

            motor_item["pos"] = motor.pos;
            motor_item["vel"] = motor.vel;
            motor_item["cur"] = motor.cur;

            motor_item["target_pos"] = motor.target_pos;
            motor_item["target_vel"] = motor.target_vel;
            motor_item["target_cur"] = motor.target_cur;

            motor_item["error"] = motor.error;

            motors[std::to_string(motor.no)] = std::move(motor_item);
        }

        result["connected_motors"] = std::move(connected_motors);
        result["motors"] = std::move(motors);

        return result;
    }

    std::string make_state_packet(AppContext& context)
    {
        crow::json::wvalue packet;

        packet["type"] = "state";
        packet["data"] = make_state_json(context);

        return packet.dump();
    }

    void enqueue_command(AppContext& context, MotorCommand command)
    {
        {
            std::lock_guard<std::mutex> lock(context.command_mutex);

            context.command_queue.push(std::move(command));
        }

        context.command_cv.notify_one();
    }

} // namespace

WebServer::WebServer(std::uint16_t port, AppContext& context)
    : port_(port), context_(context)
{
    registerRoutes();
}

void WebServer::registerRoutes()
{
    const std::filesystem::path webRoot{WEB_ROOT};

    const std::string indexFile = (webRoot / "index.html").string();
    const std::string styleFile = (webRoot / "css/style.css").string();
    const std::string scriptFile = (webRoot / "js/app.js").string();
 
    CROW_ROUTE(app_, "/")
    ([indexFile] {
        crow::response response;

        response.set_header(
            "Cache-Control",
            "no-store, no-cache, must-revalidate, max-age=0");

        response.set_static_file_info_unsafe(
            indexFile,
            "text/html");

        return response;
    });

    CROW_ROUTE(app_, "/static/style.css")
    ([styleFile] {
        crow::response response;

        response.set_header(
            "Cache-Control",
            "no-store, no-cache, must-revalidate, max-age=0");

        response.set_header(
            "Pragma",
            "no-cache");

        response.set_header(
            "Expires",
            "0");

        response.set_static_file_info_unsafe(
            styleFile,
            "text/css");

        return response;
    });

    CROW_ROUTE(app_, "/static/app.js")
    ([scriptFile] {
        crow::response response;

        response.set_header(
            "Cache-Control",
            "no-store, no-cache, must-revalidate, max-age=0");

        response.set_header(
            "Pragma",
            "no-cache");

        response.set_header(
            "Expires",
            "0");

        response.set_static_file_info_unsafe(
            scriptFile,
            "application/javascript");

        return response;
    });
    
    CROW_ROUTE(app_, "/health")([] {
        crow::json::wvalue response;
        response["status"] = "ok";
        response["service"] = "WebBaseMotorControl";
        response["version"] = "0.1.0";
        return response;
    });

    CROW_ROUTE(app_, "/api/state")
    .methods(crow::HTTPMethod::GET)
    ([this] {
        return make_state_json(context_);
    });

    CROW_ROUTE(app_, "/api/command")
    .methods(crow::HTTPMethod::POST)
    ([this](const crow::request& request)
    {
        crow::response response;
        response.set_header(
            "Content-Type",
            "application/json");

        const auto json =
            crow::json::load(request.body);

        if (!json)
        {
            response.code = 400;
            response.body =
                R"({"status":"error","message":"Invalid JSON"})";

            return response;
        }

        if (!json.has("op"))
        {
            response.code = 400;
            response.body =
                R"({"status":"error","message":"Missing op"})";

            return response;
        }

        MotorCommand command;
        command.op = std::string(json["op"].s());

        if (json.has("mode"))
        {
            command.operation_mode = std::string(json["mode"].s());
        }

        if (json.has("motor_no"))
        {
            command.motor_no = static_cast<int>(json["motor_no"].i());
        }

        if (json.has("motor_can_id"))
        {
            command.motor_can_id = static_cast<int>(json["motor_can_id"].i());
        }
        else if (json.has("motor_id"))
        {
            // 기존 프런트엔드 select_motor 호환
            command.motor_can_id = static_cast<int>(json["motor_id"].i());
        }

        if (json.has("can_id_new"))
        {
            command.can_id_new = static_cast<int>(json["can_id_new"].i());
        }

        if (json.has("control_mode"))
        {
            command.control_mode = std::string(json["control_mode"].s());
        }

        if (json.has("target_value"))
        {
            command.target_value = json["target_value"].d();
        }

        if (json.has("limit_speed"))
        {
            command.limit_speed = json["limit_speed"].d();
        }

        if (json.has("limit_current"))
        {
            command.limit_current = json["limit_current"].d();
        }

        if (json.has("value"))
        {
            command.value = json["value"].d();
        }

        if (command.op == "module_sequence_start")
        {
            if (!json.has("control_mode") ||
                !json.has("target_move_time_ms") ||
                !json.has("next_motor_delay_ms") ||
                !json.has("repeat_count") ||
                !json.has("motors"))
            {
                response.code = 400;
                response.body =
                    R"({"status":"error","message":"Missing module sequence field"})";

                return response;
            }

            if (json["motors"].t() != crow::json::type::List)
            {
                response.code = 400;
                response.body =
                    R"({"status":"error","message":"motors must be an array"})";

                return response;
            }

            command.control_mode =
                std::string(json["control_mode"].s());

            command.target_move_time_ms =
                static_cast<int>(
                    json["target_move_time_ms"].i());

            command.next_motor_delay_ms =
                static_cast<int>(
                    json["next_motor_delay_ms"].i());

            command.repeat_count =
                static_cast<int>(
                    json["repeat_count"].i());

            const auto& motorList = json["motors"].lo();

            if (motorList.empty())
            {
                response.code = 400;
                response.body =
                    R"({"status":"error","message":"No motors selected"})";

                return response;
            }

            command.module_motors.reserve(motorList.size());

            for (const auto& item : motorList)
            {
                if (item.t() != crow::json::type::Object)
                {
                    response.code = 400;
                    response.body =
                        R"({"status":"error","message":"Invalid motor item"})";

                    return response;
                }

                if (!item.has("order") ||
                    !item.has("motor_no") ||
                    !item.has("motor_can_id") ||
                    !item.has("target_1") ||
                    !item.has("target_2") ||
                    !item.has("limit_speed") ||
                    !item.has("limit_current"))
                {
                    response.code = 400;
                    response.body =
                        R"({"status":"error","message":"Missing motor sequence field"})";

                    return response;
                }

                ModuleMotorCommand motorCommand;

                motorCommand.order =
                    static_cast<int>(item["order"].i());

                motorCommand.motor_no =
                    static_cast<int>(item["motor_no"].i());

                motorCommand.motor_can_id =
                    static_cast<int>(item["motor_can_id"].i());

                motorCommand.target_1 =
                    item["target_1"].d();

                motorCommand.target_2 =
                    item["target_2"].d();

                motorCommand.limit_speed =
                    item["limit_speed"].d();

                motorCommand.limit_current =
                    item["limit_current"].d();

                command.module_motors.push_back(
                    std::move(motorCommand));
            }
        }        

        const std::string operation = command.op;

        enqueue_command(context_, std::move(command));

        crow::json::wvalue result;
        result["status"] = "queued";
        result["op"] = operation;

        response.code = 202;
        response.body = result.dump();

        return response;
    });

    CROW_ROUTE(app_, "/ws")
    .websocket(&app_)
    .onopen(
        [this](crow::websocket::connection& connection)
        {
            {
                std::lock_guard<std::mutex> lock(context_.websocket_mutex);

                context_.websocket_connections.push_back(&connection);
            }

            connection.send_text(make_state_packet(context_));

            std::cout << "Web browser connected\n";
        })
    .onmessage(
        [this](
            crow::websocket::connection&,
            const std::string& message,
            bool isBinary)
        {
            if (isBinary)
            {
                return;
            }

            const auto json = crow::json::load(message);

            if (!json)
            {
                std::cerr << "Invalid WebSocket JSON\n";
                return;
            }

            MotorCommand command;

            if (json.has("op"))
            {
                command.op = std::string(json["op"].s());
            }

            if (json.has("motor_no"))
            {
                command.motor_no = json["motor_no"].i();
            }

            if (json.has("motor_can_id"))
            {
                command.motor_can_id = json["motor_can_id"].i();
            }

            if (json.has("mode"))
            {
                command.operation_mode = std::string(json["mode"].s());
            }

            if (json.has("control_mode"))
            {
                command.control_mode = std::string(json["control_mode"].s());
            }

            if (json.has("target_value"))
            {
                command.target_value = json["target_value"].d();
            }

            if (json.has("limit_speed"))
            {
                command.limit_speed = json["limit_speed"].d();
            }

            if (json.has("limit_current"))
            {
                command.limit_current = json["limit_current"].d();
            }

            enqueue_command(
                context_,
                std::move(command));
        })
    .onclose(
        [this](
            crow::websocket::connection& connection,
            const std::string& reason,
            std::uint16_t statusCode)
        {
            {
                std::lock_guard<std::mutex> lock(
                    context_.websocket_mutex);

                auto& connections =
                    context_.websocket_connections;

                connections.erase(
                    std::remove(
                        connections.begin(),
                        connections.end(),
                        &connection),
                    connections.end());
            }

            std::cout
                << "Web browser disconnected"
                << " (code=" << statusCode
                << ", reason=" << reason
                << ")\n";
        });
}

void WebServer::broadcast_state()
{
    // state_mutex는 make_state_packet() 안에서 잠겼다가
    // 함수 반환 전에 해제됩니다.
    const std::string packet = make_state_packet(context_);

    // onopen/onclose와 연결 목록 접근을 동기화합니다.
    std::lock_guard<std::mutex> lock(context_.websocket_mutex);

    for (auto* connection : context_.websocket_connections)
    {
        if (connection == nullptr)
        {
            continue;
        }

        connection->send_text(packet);
    }
}

void WebServer::run()
{
    std::cout
        << "Web server listening on port "
        << port_
        << '\n';

    app_.loglevel(crow::LogLevel::Warning);

    app_.tick(
        std::chrono::milliseconds{100},
        [this]
        {
            broadcast_state();
        });    

    app_.bindaddr("0.0.0.0")
        .port(port_)
        .multithreaded()
        .run();
}

void WebServer::stop()
{
    app_.stop();
}