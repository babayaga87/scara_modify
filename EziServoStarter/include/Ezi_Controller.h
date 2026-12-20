#pragma once

#include "DriverConnection.h"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Define exactly one axis-count macro when building.
#if defined(AXIS_1)
constexpr size_t AXIS_COUNT = 1;
#elif defined(AXIS_2)
constexpr size_t AXIS_COUNT = 2;
#elif defined(AXIS_3)
constexpr size_t AXIS_COUNT = 3;
#elif defined(AXIS_5)
constexpr size_t AXIS_COUNT = 5;
#elif defined(AXIS_6)
constexpr size_t AXIS_COUNT = 6;
#else
#error "Define one of AXIS_1, AXIS_2, AXIS_3, AXIS_5, AXIS_6 before building."
#endif

constexpr unsigned int base_velocity = 20000;
constexpr unsigned int min_velocity = 10;

using AxisSlaves = std::array<unsigned char, AXIS_COUNT>;
using AxisPositions = std::array<int, AXIS_COUNT>;
using AxisStatuses = std::array<EZISERVO_AXISSTATUS, AXIS_COUNT>;
using AxisVelocities = std::array<int, AXIS_COUNT>;
using AxisBools = std::array<bool, AXIS_COUNT>;
using AxisPorts = std::array<int, AXIS_COUNT>;
using AxisVectors = std::array<std::vector<int>, AXIS_COUNT>;

class AxisController {
public:
    AxisController();
    ~AxisController();

    bool initializeSystem(const wchar_t* port = L"ttyUSB0",
                          unsigned int baudRate = 115200);
    bool openPort(const wchar_t* port, unsigned int baudRate = 115200);
    void closePort();
    bool isPortOpen() const;

    bool servoOn();
    bool servoOff();
    bool getPos(AxisPositions& pos);
    bool home();
    bool movePos(const AxisPositions& targets);
    void setOriginPos();
    std::string axisName(size_t idx) const;
    bool isRecording() const;
    void stopRecordingThread();
    void record();
    void stop();
    void clear();
    void initializeSystem();

private:
    static constexpr unsigned char port_id_ = 0;
    bool port_open_ = false;
    AxisSlaves slave_numbers_{};
    AxisSlaves iSlaveNos_{};
    AxisPorts nPortIDs_{};
    AxisVectors recorded_positions_;
    AxisVectors recorded_velocities_;
    std::array<double, AXIS_COUNT> gear_ratios_{};
    mutable std::mutex rec_mtx_{};
    std::atomic<bool> recording_{false};
    std::thread rec_thread_{};

    bool readAxisStatuses(AxisStatuses& statuses);
    bool readActualPositions(AxisPositions& positions);
    AxisVelocities computeVelocities(const AxisPositions& current,
                                     const AxisPositions& targets,
                                     const AxisBools& hasCommand) const;
    bool allServoOn(const AxisStatuses& statuses) const;
    void recordingThread();
};
