
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cerrno>
#include <cmath>
#include <cctype>
#include <chrono>
#include <vector>

#include <termios.h>
#include <fcntl.h>

#include <algorithm> 
#include <array>    
#include <cstring>   


#include <string>    

#include <thread>
#include <mutex>
#include <algorithm>
#include <string>
#include <array>
#include <cstring>



struct PowerSample {
    double power;
    double timestamp;
};


// Reception of power samples from GNU... represents one UDP datagram
struct PowerBlock {
    std::vector<float> samples; // Power samples from one UDP datagram
    double receiveTime;         // Host reception timestamp [s]
    uint64_t firstSampleindex; // First sample index in received stream
};

// Reception of phase samples from pico
struct PhaseSample {
    uint64_t picoTimeUs; // Pico measurement timestamp [us]
    double phaseDeg;     // Measured scan phase [degrees]
    double receiveTime;  // Host reception timestamp [s]
};

// Serial communication is continous byte stream. This struct exists to preserve unfinished commands.
struct PhaseReceiver {
    std::string pending; // unprocessed bytes
    double lastReadTime = 0.0;
};

constexpr double PI = 3.141592653589793;
constexpr double TWO_PI = 2 * PI;

// Power sample with measurement time
struct TimedPower
{
    double timeSec;
    double power;
};

// Phase sample with measurement time
struct TimedPhase 
{
    double timeSec;
    double phaseDeg;
};

// Final sychronized measurement
struct ScanSample
{
    double time;
    double power;
    double phaseRad;
};

// Keep track of revolutions
struct ScanRevolution
{
    double startTimeSec;
    double endTimeSec;
    std::vector<ScanSample> samples; // holds instances of ScanSample
};

// Unwrap phase for contionous revolution tracking

bool unwrapPhase(
    const std::vector<TimedPhase>& phase,
    std::vector<double>& unwrapped)
{
    if (phase.size() < 3)
        return false;

    unwrapped.clear();
    unwrapped.reserve(phase.size());

    // Initialize using the first phase measurement
    unwrapped.push_back(phase[0].phaseDeg * PI / 180.0);

    for (size_t i = 1; i < phase.size(); ++i)
    {
        // Measurements must be in chronological order
        if (phase[i].timeSec <= phase[i - 1].timeSec)
            return false;

        // Difference between consecutive phase measurements
        double delta =
            (phase[i].phaseDeg - phase[i - 1].phaseDeg)
            * PI / 180.0;

        // Correct discontinuities at 360 -> 0 degrees
        if (delta > PI)
            delta -= TWO_PI;

        if (delta < -PI)
            delta += TWO_PI;

        // Accumulate continuous phase
        unwrapped.push_back(unwrapped.back() + delta);
    }

    return true;
}


// Interpolate phase in the event that we cannot sample power and phase at the same timestamp (likely)
bool interpolatePhase(
    double t,
    const std::vector<TimedPhase>& phase,
    const std::vector<double>& unwrapped,
    double& result)
{
    // Find the first phase measurement after time t
    auto right = std::upper_bound(     // Find the first phase sample whose timestamp is greater than t 
        phase.begin(),
        phase.end(),
        t,
        [](double t, const TimedPhase& sample) {
            return t < sample.timeSec;
        }
    );

    // Need a phase measurement on each side of t
    if (right == phase.begin() || right == phase.end())
        return false;


    size_t i = right - phase.begin();

        // Interpolation fraction
    double a =
        (t - phase[i - 1].timeSec) /
        (phase[i].timeSec - phase[i - 1].timeSec);

    // Interpolate the unwrapped phase
    result = unwrapped[i - 1] +
             a * (unwrapped[i] - unwrapped[i - 1]);

    return true;

}


bool receivePhase(int fd, PhaseReceiver& receiver, PhaseSample& sample)
{
    char buffer[256];

    while(true)
    {
        // Check for completed line
        size_t end = receiver.pending.find('\n');

        if (end != std::string::npos)
        {

            // Extract one line and keep any remaining data in buffer for next read
            std::string line = receiver.pending.substr(0, end);
            receiver.pending.erase(0, end +1);

            // Remove carriage return
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }

            unsigned long long timestamp;
            double phase;
            char extra;

            // Parse: PHASE,timestamp,phase
            int parsed = sscanf(
                line.c_str(),
                "PHASE,%llu,%lf%c",
                &timestamp,
                &phase,
                &extra
            );

            // Ignore invalid serial messages
            if (parsed != 2 || !std::isfinite(phase) ||
                phase < 0.0 || phase >= 360.0)
            {
                continue;
            }

            // Store the measurement
            sample.picoTimeUs = timestamp;
            sample.phaseDeg = phase;
            sample.receiveTime = receiver.lastReadTime;

            return true;
        }

        // Read additional bytes from the pico
        ssize_t bytesReceived = read(fd, buffer, sizeof(buffer)); // writes serial data into buffer. return: bytesReceived = nubmer of bytes

        if (bytesReceived < 0) 
        {
            if (errno == EINTR) {
                continue;
            }


            perror("Serial receive failed");
            return false;
        }

        if (bytesReceived == 0) {
            printf("Serial connection closed\n");
            return false;
        }

        // Timestamp when the bytes reached the application
        auto now = std::chrono::steady_clock::now();

        // In seconds
        receiver.lastReadTime =
        std::chrono::duration<double>(
            now.time_since_epoch()).count();
        
        // Append received bytes to the pending buffer
        receiver.pending.append(buffer, bytesReceived);

        // limit growth
        if (receiver.pending.size() > 4096) {
            printf("Serial buffer overflow\n");
            receiver.pending.clear();
        }

    }


}


// Open serial port for communication with pico
int openSerialPort(const char* port)
{

// Open the serial device
int fd = open(port, O_RDWR | O_NOCTTY);

if (fd < 0) {
    perror("Could not open serial port");
    return -1;
}

// Read current serial port configuration
termios tty{};

if (tcgetattr(fd, &tty) != 0) {
    perror("Could not read serial settings");
    close(fd);
    return -1;
}

// Configure raw byte communication
cfmakeraw(&tty);

// Set baud rate
cfsetispeed(&tty, B115200);
cfsetospeed(&tty, B115200);

// 8 data bits, no parity, 1 stop bit
tty.c_cflag &= ~CSIZE;
tty.c_cflag |= CS8;
tty.c_cflag &= ~(PARENB | CSTOPB);

// Disable hardware flow control
tty.c_cflag &= ~CRTSCTS;

// Enable receiver and ignore modem controkl lines
tty.c_cflag |= (CLOCAL | CREAD);

// Block until at least one byte is available
tty.c_cc[VMIN] = 1;
tty.c_cc[VTIME] = 0;

// Apply configuration
if (tcsetattr(fd, TCSANOW, &tty) !=0) {
    perror("Could not configure serial port");
    close(fd);
    return -1;
}

return fd;



}


// Create UDP socket listening on specified port
int createUdpSocket(uint16_t port)
{
    // Create an IPv4 UDP socket
    int sock = socket(AF_INET, SOCK_DGRAM, 0);

    if (sock < 0) {
        printf("Socket creation failed");
        return -1;
    }

    // Configure the address and port to listen on
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_ANY);

    // Bbind the socket to the specified address
    if (bind(sock, (sockaddr*)&address, sizeof(address)) < 0) {
        perror("Socket binding failed %d\n");
        close(sock);
        return -1;
    }

    return sock;

};

// Collect (phase,power) measurement pairs at every revolution
bool collectScanRevolution(
    const std::vector<TimedPower>& power,
    const std::vector<TimedPhase>& phase,
    ScanRevolution& revolution)
{
    revolution.samples.clear();

    double start = 0.0;
    double end = 0.0;
    int crossings = 0;

    // 1. Detect two consecutive revolution boundaries (360 -> 0).. calculates the time taken for a full revolution
        for (size_t i = 1; i < phase.size(); ++i)
    {
        if (phase[i].phaseDeg < phase[i - 1].phaseDeg) 
        {
            if (crossings == 0)
                start = phase[i].timeSec;
            else
            {
                end = phase[i].timeSec;
                break;
            }

            crossings++;
        }
    }

    if (end <= start)
        return false;

    // Wait until power measurements cover the entire revolution
    if (power.empty() || power.back().timeSec < end)
        return false;
        

    // Prepare phase measurements for interpolation
    std::vector<double> unwrapped;

    if (!unwrapPhase(phase, unwrapped))
        return false;

    revolution.startTimeSec = start;
    revolution.endTimeSec = end;

    // 2. Collect power measurements within the revolution
    for (const auto& p : power)
    {
        if (p.timeSec < start || p.timeSec >= end)
            continue;

        // 3. Interpolate scan phase at the power measurement times
        double angle;

        if (!interpolatePhase(
                p.timeSec, phase, unwrapped, angle))
            return false;
    
        angle = std::fmod(angle, TWO_PI);

        if (angle < 0.0)
            angle += TWO_PI;

        revolution.samples.push_back({
            p.timeSec,
            p.power,
            angle
        });

}

    return !revolution.samples.empty();

};


// Receive UDP datagrams from SDR and store the power alongside a timestamp
bool receivePower(int sock, PowerBlock& block)
{

    static_assert(sizeof(float) == 4, "Float32 required");

    // Track number of samples received
    static uint64_t sampleCount = 0;

    // Measurement buffer
    std::array<uint8_t, 4096> buffer{};

    // Wait for a UDP datagram
    ssize_t bytesReceived = recvfrom(
        sock,
        buffer.data(),
        buffer.size(),
        0,
        nullptr,
        nullptr
    );

    if (bytesReceived < 0) {
        printf("UDP receive failed");
        return false;
    }

    // Record time of receiving packet
    auto now = std::chrono::steady_clock::now();

    // Convert to seconds & save
    block.receiveTime = std::chrono::duration<double>(now.time_since_epoch()).count();

    // Check if every UDP packet contains a whole number of Float32 measurements
    if (bytesReceived == 0 || bytesReceived % sizeof(float) != 0)
{
    printf("Invalid UDP packet size: %zd bytes\n", bytesReceived);
    return false;
}

    // Determine how many samples were received... UDP always sends an entire packet at a time
    size_t N = bytesReceived / sizeof(float); // e.g 40 byte packet received -> 40/4 = 10 power samples

    // Allocate memory for N samples
    block.samples.resize(N);

    // Copy the binary Float32 measurements
    std::memcpy(
        block.samples.data(),
        buffer.data(),
        bytesReceived
    );

    // Store first received sample index
    block.firstSampleindex = sampleCount;

    // Advance sample counter
    sampleCount += N;

    return true;


}


// TEST

/* int main()
{
    constexpr double powerRateHz = 100.0; // GNU Radio sample rate
    constexpr double phaseRateHz = 20.0;  // Simulated Pico phase rate
    constexpr double scanFreqHz  = 1.0;   // Revolutions per second

    int sock = createUdpSocket(5005);
    if (sock < 0)
        return 1;

    std::vector<TimedPower> power;
    std::vector<TimedPhase> phase;

    PowerBlock block;

    // Offset phase sampling so it does not align exactly
    // with GNU Radio's power measurements
    double nextPhaseTime = 0.025;

    printf("Listening for GNU Radio UDP measurements...\n");

    while (receivePower(sock, block))
    {
        // 1. Store received GNU Radio power measurements
        for (size_t i = 0; i < block.samples.size(); ++i)
        {
            double t =
                static_cast<double>(block.firstSampleindex + i)
                / powerRateHz;

            power.push_back({t, block.samples[i]});
        }

        if (power.empty())
            continue;

        // 2. Simulate timestamped Pico phase measurements
        while (nextPhaseTime <= power.back().timeSec)
        {
            double angleDeg = std::fmod(
                360.0 * scanFreqHz * nextPhaseTime,
                360.0
            );

            phase.push_back({nextPhaseTime, angleDeg});

            nextPhaseTime += 1.0 / phaseRateHz;
        }

        // 3. Collect one complete revolution
        ScanRevolution revolution{};

        if (collectScanRevolution(power, phase, revolution))
        {
            printf("\nComplete revolution detected!\n");

            printf(
                "Start: %.3f s | End: %.3f s\n",
                revolution.startTimeSec,
                revolution.endTimeSec
            );

            printf(
                "Synchronized samples: %zu\n",
                revolution.samples.size()
            );

            // Display every 10th synchronized measurement
            for (size_t i = 0; i < revolution.samples.size(); i += 10)
            {
                const auto& s = revolution.samples[i];

                printf(
                    "t=%.3f s | Power=%.4f | Phase=%.2f deg\n",
                    s.time,
                    s.power,
                    s.phaseRad * 180.0 / PI
                );
            }

            close(sock);
            return 0;
        }
    }

    close(sock);
    return 1;
} */


// PRACTICAL IMPLEMENTATION
void runConscan(int sock, int fd)
{
    constexpr double powerRateHz = 100.0; // Current GNU Radio test setup

    std::vector<TimedPower> power;
    std::vector<TimedPhase> phase;

    std::mutex phaseMutex;

    // 1. Continuously receive phase measurements from Pico
    std::thread phaseThread([&]()
    {
        PhaseReceiver receiver;
        PhaseSample sample;

        bool firstPhase = true;
        uint64_t picoStart = 0;
        double hostStart = 0.0;

        while (receivePhase(fd, receiver, sample))
        {
            // Approximate initial offset between Pico and host clocks
            if (firstPhase)
            {
                picoStart = sample.picoTimeUs;
                hostStart = sample.receiveTime;
                firstPhase = false;
            }

            // Convert Pico timestamp to approximate host time.. assuming host starts at the same time as pico, but with a small offset
            double t = hostStart +
                (static_cast<double>(sample.picoTimeUs) -
                 static_cast<double>(picoStart)) / 1e6;

            // Store phase measurement
            std::lock_guard<std::mutex> lock(phaseMutex);

            phase.push_back({t, sample.phaseDeg});
        }
    });

    // Receiver runs independently of UDP receiver
    phaseThread.detach();

    // 2. Continuously receive GNU Radio power measurements
    PowerBlock block;

    bool firstPower = true;
    double powerStartTime = 0.0;
    uint64_t powerStartIndex = 0;

    printf("Receiving power and phase measurements...\n");

    while (true)
    {
        if (!receivePower(sock, block))
            continue;

        // Approximate acquisition time of the first power sample
        if (firstPower)
        {
            powerStartTime = block.receiveTime -
                (block.samples.size() - 1) / powerRateHz;

            powerStartIndex = block.firstSampleindex;
            firstPower = false;
        }

        // Convert UDP block into individual timestamped power samples
        for (size_t i = 0; i < block.samples.size(); ++i)
        {
            double t = powerStartTime +
                (block.firstSampleindex + i - powerStartIndex)
                / powerRateHz;

            power.push_back({t, block.samples[i]});
        }

        // 3. Collect completed revolutions
        while (true)
        {
            ScanRevolution revolution{};

            {
                // Prevent phase measurements being modified during processing
                std::lock_guard<std::mutex> lock(phaseMutex);

                if (!collectScanRevolution(power, phase, revolution))
                    break;

                // Remove phase measurements from completed revolution
                auto phaseEnd = std::lower_bound(
                    phase.begin(),
                    phase.end(),
                    revolution.endTimeSec,
                    [](const TimedPhase& p, double t) {
                        return p.timeSec < t;
                    }
                );

                if (phaseEnd != phase.begin())
                {
                    phase.erase(phase.begin(), std::prev(phaseEnd));
                }
            }

            // Remove power measurements from completed revolution
            auto powerEnd = std::lower_bound(
                power.begin(),
                power.end(),
                revolution.endTimeSec,
                [](const TimedPower& p, double t) {
                    return p.timeSec < t;
                }
            );

            power.erase(power.begin(), powerEnd);

            // 4. Display completed revolution
            printf("\nComplete revolution!\n");

            printf(
                "Start: %.3f s | End: %.3f s\n",
                revolution.startTimeSec,
                revolution.endTimeSec
            );

            printf(
                "Synchronized samples: %zu\n",
                revolution.samples.size()
            );

            for (size_t i = 0; i < revolution.samples.size(); i += 10)
            {
                const auto& s = revolution.samples[i];

                printf(
                    "Power: %.4f | Phase: %.2f deg\n",
                    s.power,
                    s.phaseRad * 180.0 / PI
                );
            }

            // Later: calculate p_m, z_k and Equations 4.90/4.91
        }
    }

} 



/* int main()
{
    // Identify actual Pico USB serial port
    int fd = openSerialPort("/dev/ttyACM0");

    if (fd < 0) {
        return 1;
    }

    PhaseReceiver receiver;
    PhaseSample sample;

    printf("Listening for scan phase measurements...\n");

    while (receivePhase(fd, receiver, sample))
    {
        printf(
            "Phase: %.2f deg | Pico: %llu us | Host: %.6f s\n",
            sample.phaseDeg,
            (unsigned long long)sample.picoTimeUs,
            sample.receiveTime
        );
    }

    close(fd);
    return 0;
} */



// UDP test only
/* int main()
{


    int sock = createUdpSocket(5005);

    if (sock < 0) {
        return 1;
    }

    printf("Listening for UDP power measurements...\n");

    PowerBlock block;

    while (true) 
    {
        if (receivePower(sock, block))
    {
        printf(
            "Received %zu samples, starting at index %llu\n",
            block.samples.size(),
            (unsigned long long)block.firstSampleindex
        );

        for (float power : block.samples)
        {
            printf("%.4f\n", power);
        }

    }


}

close(sock);
return 0;

}
 */