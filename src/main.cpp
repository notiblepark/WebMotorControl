
#include "AppContext.hpp"
#include "can/CANController_SocketCan.h"
#include "web/WebServer.hpp"
#include "web/WebBridge.hpp"
#include "motor/MotorController_MyActuator.h"

#include <chrono>
#include <exception>
#include <iostream>
#include <string>
#include <thread>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <cstdlib>
#include <net/if.h>
#include <sys/wait.h>


class TerminalInput
{
public:
    TerminalInput()
    {
        if (!isatty(STDIN_FILENO))
        {
            return;
        }

        if (tcgetattr(STDIN_FILENO, &original_) != 0)
        {
            return;
        }

        termios raw = original_;

        // ICANON: Enter 없이 입력
        // ECHO: 입력 문자를 화면에 표시하지 않음
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));

        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;

        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0)
        {
            enabled_ = true;
        }
    }

    ~TerminalInput()
    {
        if (enabled_)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &original_);
        }
    }

    bool keyHit() const
    {
        pollfd descriptor{};
        descriptor.fd = STDIN_FILENO;
        descriptor.events = POLLIN;

        return ::poll(&descriptor, 1, 0) > 0 &&
               (descriptor.revents & POLLIN) != 0;
    }

    int getChar() const
    {
        unsigned char character{};

        const ssize_t result =
            ::read(STDIN_FILENO, &character, 1);

        if (result == 1)
        {
            return character;
        }

        return -1;
    }

private:
    termios original_{};
    bool enabled_{false};
};

namespace
{
    void setCanState(AppContext& context, const std::string& state, const std::string& log)
    {
        std::lock_guard<std::mutex> lock( context.state_mutex);

        context.state.can = state;
        context.state.log = log;
    }

    bool executeCommand(const char* command)
    {
        const int result = std::system(command);

        if (result == -1)
        {
            return false;
        }

        if (!WIFEXITED(result))
        {
            return false;
        }

        return WEXITSTATUS(result) == 0;
    }

    bool configureCanInterface(const std::string& interfaceName)
    {
        if (interfaceName != "can0")
        {
            std::cerr
                << "Unsupported CAN interface: "
                << interfaceName
                << '\n';

            return false;
        }

        // USB-CAN이 아직 연결되지 않은 상태
        if (::if_nametoindex(interfaceName.c_str()) == 0)
        {
            return false;
        }

        // 이미 DOWN이어도 실패를 무시합니다.
        executeCommand(
            "/usr/bin/sudo -n "
            "/usr/sbin/ip link set can0 down");

        if (!executeCommand(
                "/usr/bin/sudo -n "
                "/usr/sbin/ip link set can0 type can "
                "bitrate 1000000 restart-ms 100"))
        {
            return false;
        }

        if (!executeCommand(
                "/usr/bin/sudo -n "
                "/usr/sbin/ip link set can0 up"))
        {
            return false;
        }

        return true;
    }

    void waitForReconnect(AppContext& context)
    {
        for (int count = 0;
            count < 10 && context.running.load();
            ++count)
        {
            std::this_thread::sleep_for(
                std::chrono::milliseconds{100});
        }
    }

    void enqueueMotorScan(AppContext& context)
    {
        MotorCommand command;
        command.op = "scan_motor";

        {
            std::lock_guard<std::mutex> lock(context.command_mutex);

            context.command_queue.push(std::move(command));
        }

        context.command_cv.notify_one();
    }    

    // void canReceiveLoop(AppContext& context, WebBridge& webBridge)
    // {
    //     std::cout << "CAN receive thread started\n";

    //     while (context.running.load())
    //     {
    //         can_msg RxCanMessage{};

    //         const int result = INNOusb2can_RecvCanMessage(&RxCanMessage);

    //         if (result == INNO_CAN_SUCCESS)
    //         {
    //             {
    //                 std::lock_guard<std::mutex> lock(context.state_mutex);

    //                 context.state.can = "ONLINE";
    //                 context.state.event = "can_rx";
    //                 context.state.log = "CAN frame received, ID=" + std::to_string(RxCanMessage.msg_id);
    //             }

    //             // 이후 이 위치에서 모터 프로토콜을 해석합니다.
    //             // std::cerr << "INNO_CAN_SUCCESS " << RxCanMessage.msg_id << " " << RxCanMessage.data_length << '\n';
    //             MyActuator_ReceivedDataPrecess(&RxCanMessage);
    //             // webBridge.processReceivedCanMessage(RxCanMessage);
    //             webBridge.onCanMessageReceived();
    //             continue;
    //         }

    //         if (result == INNO_CAN_TIMEOUT)
    //         {
    //             // 프레임이 없는 정상적인 timeout입니다.
    //             continue;
    //         }

    //         if (result == INNO_CAN_NOT_CONNECTED)
    //         {
    //             setCanState(context, "OFFLINE", "USB CAN device disconnected");

    //             std::cerr << "USB CAN device disconnected\n";

    //             break;
    //         }

    //         if (result == INNO_CAN_NOT_INITIALIZED)
    //         {
    //             setCanState( context, "OFFLINE", "CAN device is not initialized");

    //             std::cerr  << "CAN device is not initialized\n";

    //             break;
    //         }

    //         setCanState(context, "ERROR", "CAN receive error");

    //         std::cerr << "CAN receive error: " << result << '\n';

    //         // 반복적인 오류 로그가 너무 빠르게 쌓이지 않도록
    //         // 잠시 대기합니다.
    //         std::this_thread::sleep_for(std::chrono::milliseconds{100});
    //     }

    //     std::cout << "CAN receive thread stopped\n";
    // }

    void canManagerLoop(AppContext& context, WebBridge& webBridge, const std::string& interfaceName)
    {
        std::cout << "CAN manager thread started\n";

        bool connected = false;
        bool firstWaitLog = true;
        int consecutiveIoErrors = 0;

        while (context.running.load())
        {
            if (!connected)
            {
                INNOusb2can_Close();

                if (::if_nametoindex(interfaceName.c_str()) == 0)
                {
                    setCanState(
                        context,
                        "OFFLINE",
                        "Waiting for USB-CAN device");

                    if (firstWaitLog)
                    {
                        std::cout
                            << "Waiting for USB-CAN device: "
                            << interfaceName
                            << '\n';

                        firstWaitLog = false;
                    }

                    waitForReconnect(context);
                    continue;
                }

                setCanState(context, "WAIT", "Configuring CAN interface");

                if (!configureCanInterface(interfaceName))
                {
                    setCanState(context, "OFFLINE", "Failed to configure CAN interface");

                    waitForReconnect(context);
                    continue;
                }

                const int initResult = INNOusb2can_Init(interfaceName.c_str());

                if (initResult != INNO_CAN_SUCCESS)
                {
                    setCanState(context, "OFFLINE", "Failed to initialize CAN socket");

                    waitForReconnect(context);
                    continue;
                }

                connected = true;
                firstWaitLog = true;
                consecutiveIoErrors = 0;

                setCanState(context, "ONLINE", "USB-CAN connected: " + interfaceName);

                std::cout
                    << "USB-CAN connected: "
                    << interfaceName
                    << '\n';

                // 새 CAN 장치에서는 기존 모터 목록을 믿을 수 없으므로
                // 자동으로 다시 검색합니다.
                enqueueMotorScan(context);

                continue;
            }

            can_msg receivedMessage{};

            const int result = INNOusb2can_RecvCanMessage(&receivedMessage);

            if (result == INNO_CAN_SUCCESS)
            {
                consecutiveIoErrors = 0;

                MyActuator_ReceivedDataPrecess(&receivedMessage);

                webBridge.onCanMessageReceived();

                continue;
            }

            if (result == INNO_CAN_TIMEOUT)
            {
                consecutiveIoErrors = 0;
                continue;
            }

            if (result == INNO_CAN_NOT_CONNECTED || result == INNO_CAN_NOT_INITIALIZED)
            {
                std::cerr 
                    << "USB-CAN disconnected\n";

                connected = false;

                setCanState(context, "OFFLINE", "USB-CAN disconnected");

                INNOusb2can_Close();

                continue;
            }

            if (result == INNO_CAN_IO_ERROR)
            {
                ++consecutiveIoErrors;

                std::cerr
                    << "CAN I/O error: "
                    << consecutiveIoErrors
                    << '\n';

                // 일시적인 오류 한 번으로 재연결하지 않습니다.
                if (consecutiveIoErrors >= 3)
                {
                    connected = false;
                    consecutiveIoErrors = 0;

                    setCanState(context, "OFFLINE", "CAN I/O error; reconnecting");

                    INNOusb2can_Close();
                }
                else
                {
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds{100});
                }

                continue;
            }

            std::cerr
                << "Unknown CAN receive result: "
                << result
                << '\n';

            connected = false;

            setCanState(context, "OFFLINE", "Unknown CAN error; reconnecting");

            INNOusb2can_Close();
        }

        INNOusb2can_Close();

        std::cout << "CAN manager thread stopped\n";
    }


}

int main(int argc, char* argv[])
{
    const std::string interfaceName =argc >= 2 ? argv[1] : "can0";

    //SocketCanTransport canTransport{interfaceName};

    AppContext context;

    WebServer server{8000, context};
    WebBridge webBridge{context};

    std::thread canReceiveThread;
    std::thread webBridgeThread;
    std::thread webServerThread;

    // bool canInitialized = false;
    int exitCode = 0;

    try
    {
        // const int initResult = INNOusb2can_Init(interfaceName.c_str());

        // if (initResult == INNO_CAN_SUCCESS)
        // {
        //     canInitialized = true;

        //     setCanState(context, "ONLINE", "CAN device initialized: " + interfaceName);

        //     canReceiveThread = std::thread( canReceiveLoop, std::ref(context), std::ref(webBridge));

        //     std::cout << "CAN device initialized: " << interfaceName << '\n';
        // }
        // else
        // {
        //     // CAN 장치가 없어도 웹서버는 실행합니다.
        //     setCanState(context, "OFFLINE", "CAN initialization failed");

        //     std::cerr << "CAN initialization failed: " << initResult << '\n';
        // }        

        webBridgeThread = std::thread(
            [&webBridge]
            {
                webBridge.run();
            });
        
        canReceiveThread = std::thread(
            canManagerLoop,
            std::ref(context),
            std::ref(webBridge),
            interfaceName);

        webServerThread = std::thread(
            [&server]()
            {
                server.run();
            });

        std::this_thread::sleep_for(std::chrono::milliseconds{500});

        std::cout << "\nAvailable commands:\n";
        std::cout << "  q or Q  : stop application\n";

        std::string command;
        TerminalInput keyboard;

        int txID = 0;
        int muiltindex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND;

        while (context.running.load())
        {
            MyActuator_ProcessMotorControlCommands();

            if (keyboard.keyHit())
            {
                const int command = keyboard.getChar();

                switch (command)
                {
                    case 'q':
                    case 'Q':
                        std::cout << "\nQuit\n";
                        context.running.store(false);
                        break;

                    case 's':
                    case 'S':
                        // std::cout << "\nStatus command\n";
                        std::cout << "scan command selected\n";

                        MyActuator_ScanMotor();
                        std::this_thread::sleep_for(std::chrono::milliseconds{300});
                        MyActuator_SortDetectedMotorListByCanId();
                        MyActuator_DisplayMotorList();
                        break;

                    case '1':
                        txID = 18;
                        muiltindex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND;

                        std::cout << "test command selected\n";
                        MyActuator_V4_AbsMultiPositionControl(txID, 50, 60.0, muiltindex);
                        break;

                    case '2':
                        txID = 18;
                        muiltindex = MYACTUATOR_V4_INDEX_SINGLE_COMMAND;

                        std::cout << "test command selected\n";
                        MyActuator_V4_AbsMultiPositionControl(txID, 50, 00.0, muiltindex);
                        break;                        

                    default:
                        std::cout
                            << "\nUnknown key: "
                            << static_cast<char>(command)
                            << '\n';
                        break;
                }
            }
            // std::cout << "> " << std::flush;

            // if (!std::getline(std::cin, command))
            // {
            //     // Ctrl+D 또는 SSH 표준입력 종료
            //     break;
            // }

            // if (command == "quit" || command == "exit")
            // {
            //     std::cout << "Application shutdown requested\n";
            //     break;
            // }

            // if (command == "status")
            // {
            //     std::lock_guard<std::mutex> lock(
            //         context.state_mutex);

            //     std::cout
            //         << "CAN: " << context.state.can << '\n'
            //         << "Log: " << context.state.log << '\n';

            //     continue;
            // }

            // if (!command.empty())
            // {
            //     std::cout
            //         << "Unknown command: "
            //         << command
            //         << '\n';
            // }

            std::this_thread::sleep_for(std::chrono::milliseconds{50});
        }
    }

    catch (const std::exception& error)
    {
        std::cerr
            << "Application error: "
            << error.what()
            << '\n';

        exitCode = 1;
    }
    catch (...)
    {
        std::cerr << "Unknown application error\n";
        exitCode = 1;
    }

    // 모든 작업 스레드에 종료를 요청합니다.
    context.running.store(false);

    // command_cv에서 대기 중인 WebBridge를 깨웁니다.
    webBridge.stop();

    // Crow 서버 정지 요청
    server.stop();

    // CAN receive() timeout 후 수신 스레드가 종료됩니다.
    if (canReceiveThread.joinable())
    {
        canReceiveThread.join();
    }

    if (webBridgeThread.joinable())
    {
        webBridgeThread.join();
    }

    if (webServerThread.joinable())
    {
        webServerThread.join();
    }

    // 수신 스레드가 종료된 후 CAN 객체를 해제합니다.
    // if (canInitialized)
    // {
    //     INNOusb2can_Close();
    // }

    INNOusb2can_Close();

    std::cout << "Application stopped\n";

    return exitCode;
}

// SocketCanTransport can(interfaceName);

// CanFrame frame;
// frame.id = 0x123;
// frame.length = 8;
// frame.data = {
//     0x01, 0x02, 0x03, 0x04,
//     0x05, 0x06, 0x07, 0x08
// };
// usleep(100000); // Sleep for 100 milliseconds

// for(int i=0; i<500; i++)
// {
//     frame.id = 0x123;
//     frame.data[0] = 0x11;
//     frame.data[1] = 0x22;
//     frame.data[2] = 0x33;
//     frame.data[3] = 0x44;
//     frame.data[4] = 0x55;
//     frame.data[5] = 0x66;
//     frame.data[6] = 0x77;
//     frame.data[7] = 0x88;
    
//     can.send(frame);

//     usleep(20000); // Sleep for 100 milliseconds
// }

// for(int i=0; i<10; i++)
// {
//     frame.id = 0x234;
//     frame.data[0] = 0x11;
//     frame.data[1] = 0x22;
//     frame.data[2] = 0x33;
//     frame.data[3] = 0x44;
//     frame.data[4] = 0x55;
//     frame.data[5] = 0x66;
//     frame.data[6] = 0x77;
//     frame.data[7] = 0x88;

//     can.send(frame);

//     std::cout
//         << "CAN frame sent through "
//         << interfaceName
//         << ": ID=0x"
//         << std::hex
//         << std::uppercase
//         << frame.id
//         << std::dec
//         << '\n';


//     const auto frameRx =can.receive(std::chrono::seconds(10));

//     if (!frameRx)
//     {
//         std::cout << "Receive timeout\n";
//         return 0;
//     }
//         std::cout
//         << "Received ID=0x"
//         << std::hex
//         << std::uppercase
//         << frameRx->id
//         << std::dec
//         << " DLC="
//         << frameRx->length
//         << " Data=";

//     for (std::size_t index = 0; index < frameRx->length; ++index)
//     {
//         std::cout
//             << ' '
//             << std::hex
//             << std::setw(2)
//             << std::setfill('0')
//             << static_cast<unsigned>(frameRx->data[index]) 
//             << std::endl;    
//     }            
// }