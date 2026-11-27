#pragma once

#include <mutex>

// for shared pointing state between threads
struct PointingState
{
    double predictedAz = 0.0;
    double predictedEl = 0.0;

    double correctionAz = 0.0;
    double correctionEl = 0.0;

    bool predictionValid = true;
    bool correctionValid = false; // todo: implement conscan
};

// Shared between the different host threads
extern PointingState pointing;
extern std::mutex pointingMutex;

// Functions implemented in the existing code files
void runSgp4(int noradId);
// void runConscan(int sock, int fd); kkk

int createUdpSocket(uint16_t port);
int openSerialPort(const char* port);
