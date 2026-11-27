#include "host_state.hpp"
#include "tle_updater.hpp"
#include <cstdio>
#include <cmath>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <cerrno>
#include <string>


// Shared pointing state between threads
PointingState pointing;
std::mutex pointingMutex;




// transmit a complete message to the Pico over USB
bool writeSerial(int fd, const char* data, size_t length)
{
    size_t sent = 0;

    while (sent < length)
    {
        ssize_t n = write(fd, data + sent, length - sent);

        if (n < 0 && errno == EINTR)
            continue;

        if (n <= 0)
        {
            perror("Serial write failed");
            return false;
        }

        sent += static_cast<size_t>(n);
    }

    return true;
}


// Send final AZ/EL motor targets to Pico
bool sendTargetsToPico(int fd, double az, double el)
{
    if (!std::isfinite(az) || !std::isfinite(el))
        return false;

    char command[80];

    int length = std::snprintf(
        command,
        sizeof(command),
        "AZ%.1f\nEL%.1f\n",
        az,
        el
    );

    if (length < 0 ||
        static_cast<size_t>(length) >= sizeof(command))
        return false;

    return writeSerial(fd, command, static_cast<size_t>(length));
}



// DEBUG
/* int main()
{
    // Reads tle.txt, initializes SGP4, and continuously
    // prints predicted AZ/EL and range every 500 ms.
    runSgp4();

    return 0;
} */


// NEW
int main(int argc, char* argv[])
{


    // Validate NORAD ID
    std::string id = argv[1];

    if (id.empty() ||
        id.size() > 5 ||
        id.find_first_not_of("0123456789") != std::string::npos)
    {
        std::printf("Invalid NORAD ID\n");
        return 1;
    }

    int noradId = std::stoi(id);

    if (noradId <= 0)
    {
        std::printf("Invalid NORAD ID\n");
        return 1;
    }

    std::printf("Selected NORAD ID: %d\n", noradId);

    // Open GNU UDP receiver
    int sock = createUdpSocket(5005);

    if (sock < 0)
    {
        std::printf("Failed to create UDP socket\n");
        return 1;
    }

    // Open Pico USB serial connection
    int fd = openSerialPort("/dev/ttyACM0");

    if (fd < 0)
    {
        std::printf("Failed to open serial port\n");
        close(sock);
        return 1;
    }


    // Start automatic TLE updating
    std::thread tleThread(runTleUpdater, noradId);

    // Start continuous SGP4 propagation
    std::thread sgp4Thread(runSgp4, noradId);

    // TODO: Start conical scanning
    // std::thread conscanThread(runConscan, sock, fd);

    constexpr double PI = 3.141592653589793;
    constexpr double scanRadius = 0.5;  // degrees
    constexpr double scanPeriod = 10.0; // seconds

    auto scanStart = std::chrono::steady_clock::now();

    // Main thread generates motor targets
    while (true)
    {
        PointingState current;

        // Copy the most recently calculated values
    {
        std::lock_guard<std::mutex> lock(pointingMutex);
        current = pointing;
    }


    if (current.predictionValid)
    {
        double targetAz = current.predictedAz;
        double targetEl = current.predictedEl;

        
        if (current.correctionValid)
        {
            targetAz += current.correctionAz;
            targetEl += current.correctionEl;
        }

            // quick test integration: display commands only
            printf(
                "TARGET AZ = %.2f | EL = %.2f\n",
                targetAz,
                targetEl
            );


    // todo: send targets to Pico
constexpr bool ENABLE_MOTOR_COMMANDS = true;

    if (ENABLE_MOTOR_COMMANDS)
    {
        // Do not send below-horizon targets
       if (targetEl >= 10.0)
       {
            if (!sendTargetsToPico(fd, targetAz, targetEl))
            {
                std::printf("Failed to send targets to Pico\n");
                break;
            } 
        } else {
            std::printf("Target below horizon, not sending to Pico\n");
        }
    }


    std::this_thread::sleep_for(
    std::chrono::milliseconds(500)
        );


    // todo: add proper shutdown

}
    }
    };


// OLD
/* int main()
{
    // Open GNU UDP receiver
    int sock = createUdpSocket(5005);

    if (sock < 0)
    {
        std::printf("Failed to create UDP socket\n");
        return 1;
    }

    // Open Pico USB serial connection
    int fd = openSerialPort("/dev/ttyACM0");

    if (fd < 0)
    {
        std::printf("Failed to open serial port\n");
        close(sock);
        return 1;
    }

    // Start SGP4 propagation and conscan in a seperate thread
    std::thread sgp4Thread(runSgp4);
    // todo: implement conscan: std::thread conscanThread(runConscan, sock, fd);

    constexpr double PI = 3.141592653589793;
    constexpr double scanRadius = 0.5;  // degrees
    constexpr double scanPeriod = 10.0; // seconds

    auto scanStart = std::chrono::steady_clock::now();

    // Main thread generates motor targets
    while (true)
    {
        PointingState current;

        // Copy the most recently calculated values
    {
        std::lock_guard<std::mutex> lock(pointingMutex);
        current = pointing;
    }


    if (current.predictionValid)
    {
        double targetAz = current.predictedAz;
        double targetEl = current.predictedEl;

        
        if (current.correctionValid)
        {
            targetAz += current.correctionAz;
            targetEl += current.correctionEl;
        }

            // quick test integration: display commands only
            printf(
                "TARGET AZ = %.2f | EL = %.2f\n",
                targetAz,
                targetEl
            );


    // todo: send targets to Pico
constexpr bool ENABLE_MOTOR_COMMANDS = true;

    if (ENABLE_MOTOR_COMMANDS)
    {
        // Do not send below-horizon targets
       if (targetEl >= 10.0)
       {
            if (!sendTargetsToPico(fd, targetAz, targetEl))
            {
                std::printf("Failed to send targets to Pico\n");
                break;
            } 
        } else {
            std::printf("Target below horizon, not sending to Pico\n");
        }
    }


    std::this_thread::sleep_for(
    std::chrono::milliseconds(500)
        );


    // todo: add proper shutdown

}
    }
    }; */
