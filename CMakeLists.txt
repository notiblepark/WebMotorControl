cmake_minimum_required(VERSION 3.20)

project(WebBaseMotorControl
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(FetchContent)

set(CROW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CROW_BUILD_TESTS OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    Crow
    GIT_REPOSITORY https://github.com/CrowCpp/Crow.git
    GIT_TAG v1.3.3
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(Crow)

add_executable(motor_server
    src/main.cpp
    src/web/WebServer.cpp
    src/web/WebBridge.cpp
    src/can/SocketCanTransport.cpp
    src/can/CANController_SocketCan.cpp
    src/motor/MotorController_MyActuator.cpp
)

target_include_directories(motor_server
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(motor_server
    PRIVATE
        Crow::Crow
)

target_compile_options(motor_server
    PRIVATE
        -Wall
        -Wextra
        -Wpedantic
)

set(WEB_SOURCE_DIR  ${CMAKE_CURRENT_SOURCE_DIR}/frontend)
set(WEB_OUTPUT_DIR  ${CMAKE_CURRENT_BINARY_DIR}/www)

target_compile_definitions(motor_server
    PRIVATE
        WEB_ROOT="${WEB_OUTPUT_DIR}"
)

add_custom_target(copy_frontend ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${WEB_SOURCE_DIR}"
        "${WEB_OUTPUT_DIR}"
    COMMENT "Copying frontend files"
)

add_dependencies(motor_server copy_frontend)
