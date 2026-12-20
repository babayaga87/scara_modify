#include "Ezi_Controller.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

AxisController::AxisController() {
    int portDefaults[6] = {0, 0, 0, 0, 0, 0};
    unsigned char slaveDefaults[6] = {0, 1, 2, 3, 4, 5};
    gear_ratios_.fill(1.0);
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        nPortIDs_[i] = portDefaults[i];
        iSlaveNos_[i] = slaveDefaults[i];
        slave_numbers_[i] = slaveDefaults[i];
    }
}

AxisController::~AxisController() {
    stopRecordingThread();
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        FAS_Close(nPortIDs_[i]);
    }
}

constexpr size_t MAX_BUFFERS = 8;
// AxisVectors recorded_positions;
std::mutex rec_mtx;
std::atomic<bool> recording{false};
std::thread rec_thread;

std::string AxisController::axisName(size_t idx) const {
    return "Motor " + std::to_string(idx + 1);
}

bool AxisController::isRecording() const {
    return recording_.load();
}


void AxisController::closePort() {
    if (!port_open_) {
        return;
    }

    FAS_Close(port_id_);
    port_open_ = false;
}

void AxisController::setOriginPos() {
    AxisStatuses statuses{};
    if (!readAxisStatuses(statuses)) {
        std::cout << "Function(FAS_GetAxisStatus) failed." << std::endl;
        return;
    }

    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        if (statuses[i].FFLAG_MOTIONING) {
            std::cout << axisName(i) << " is moving. Stop motion before setpos." << std::endl;
            return;
        }
    }

    bool allOk = true;
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        if (FAS_SetCommandPos(nPortIDs_[i], iSlaveNos_[i], 0) != FMM_OK) {
            std::cout << axisName(i) << " set command position failed." << std::endl;
            allOk = false;
        }
        if (FAS_SetActualPos(nPortIDs_[i], iSlaveNos_[i], 0) != FMM_OK) {
            std::cout << axisName(i) << " set actual position failed." << std::endl;
            allOk = false;
        }
    }

    if (allOk) {
        std::cout << "All axes positions set to 0." << std::endl;
    }
}

bool AxisController::isPortOpen() const {
    return port_open_;
}

bool AxisController::openPort(const wchar_t* port, unsigned int baudRate) {
    if (port_open_) {
        closePort();
    }

    if (FAS_Connect(port, baudRate, port_id_) == false) {
        std::cout << "Connection failed." << std::endl;
        port_open_ = false;
        return false;
    }

    port_open_ = true;
    return true;
}

bool AxisController::readAxisStatuses(AxisStatuses& statuses) {
    if (!port_open_) {
        return false;
    }

    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (FAS_GetAxisStatus(port_id_, slave_numbers_[axis],
                              &statuses[axis].dwValue) != FMM_OK) {
            std::cout << "Failed to read status for axis " << axis + 1 << "."
                      << std::endl;
            return false;
        }
    }
    return true;
}

bool AxisController::readActualPositions(AxisPositions& positions) {
    if (!port_open_) {
        return false;
    }

    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (FAS_GetActualPos(port_id_, slave_numbers_[axis],
                             &positions[axis]) != FMM_OK) {
            std::cout << "Failed to read position for axis " << axis + 1 << "."
                      << std::endl;
            return false;
        }
    }
    return true;
}

AxisVelocities AxisController::computeVelocities(const AxisPositions& current,
                                                 const AxisPositions& targets,
                                                 const AxisBools& hasCommand) const {
    AxisVelocities velocities{};
    velocities.fill(static_cast<int>(base_velocity));

    long long maxDistance = 0;
    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (!hasCommand[axis]) {
            continue;
        }
        const auto distance = std::llabs(
            static_cast<long long>(targets[axis]) - current[axis]);
        maxDistance = std::max(maxDistance, distance);
    }

    if (maxDistance == 0) {
        return velocities;
    }

    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (!hasCommand[axis]) {
            continue;
        }
        const auto distance = std::llabs(
            static_cast<long long>(targets[axis]) - current[axis]);
        if (distance == 0) {
            continue;
        }

        const auto scaled = static_cast<unsigned int>(
            (distance * base_velocity) / maxDistance);
        velocities[axis] = static_cast<int>(std::max(min_velocity, scaled));
    }
    return velocities;
}

bool AxisController::allServoOn(const AxisStatuses& statuses) const {
    for (const auto& st : statuses) {
        if (!st.FFLAG_SERVOON) return false;
    }
    return true;
}

void AxisController::initializeSystem() {
    const wchar_t* sPort = L"ttyUSB0";
    unsigned int dwBaudRate = 115200;

    bool allOk = true;
    if (!openPort(sPort, dwBaudRate)) {
        allOk = false;
    }

    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        if (!Driver_Connection(sPort, dwBaudRate, nPortIDs_[i], iSlaveNos_[i])) {
            allOk = false;
            std::cout << axisName(i) << " connection failed." << std::endl;
        }
    }

    if (!allOk) {
        std::cout << "One or more connections failed. GUI will still open."
                  << std::endl;
    }
    return allOk;
}

bool AxisController::servoOn() {
    if (!port_open_) {
        std::cout << "Open the controller port before enabling servos." << std::endl;
        return false;
    }

    bool allOk = true;
    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (!ServoOn(port_id_, slave_numbers_[axis])) {
            std::cout << "Servo ON failed for axis " << axis + 1 << "."
                      << std::endl;
            allOk = false;
        }
    }

    if (allOk) {
        std::cout << "All " << AXIS_COUNT << " servos ON successfully." << std::endl;
    }
    return allOk;
}

bool AxisController::servoOff() {
    if (!port_open_) {
        std::cout << "Open the controller port before disabling servos." << std::endl;
        return false;
    }

    bool allOk = true;
    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (!ServoOff(port_id_, slave_numbers_[axis])) {
            std::cout << "Servo OFF failed for axis " << axis + 1 << "."
                      << std::endl;
            allOk = false;
        }
    }
    return allOk;
}

bool AxisController::getPos(AxisPositions& pos) {
    return readActualPositions(pos);
}

bool AxisController::home() {
    AxisStatuses statuses{};
    if (!readAxisStatuses(statuses)) {
        std::cout << "Function(FAS_GetAxisStatus) failed." << std::endl;
        return false;
    }

    if (!allServoOn(statuses)) {
        std::cout << "Some servos are OFF. Turn them ON before homing." << std::endl;
        return false;
    }

    std::cout << "Sending homing commands to all motors..." << std::endl;
    for (size_t i = 0; i < AXIS_COUNT; ++i) {
        if (FAS_MoveSingleAxisAbsPos(nPortIDs_[i], iSlaveNos_[i], 0, base_velocity) != FMM_OK) {
            std::cout << axisName(i) << " homing command failed." << std::endl;
            return false;
        }
    }

    AxisBools done{};
    std::cout << "Waiting for all motors to complete homing..." << std::endl;
    while (true) {
        bool allDone = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        for (size_t i = 0; i < AXIS_COUNT; ++i) {
            if (done[i]) continue;
            if (FAS_GetAxisStatus(nPortIDs_[i], iSlaveNos_[i], &(statuses[i].dwValue)) ==
                FMM_OK) {
                done[i] = !statuses[i].FFLAG_MOTIONING;
                if (done[i]) {
                    std::cout << axisName(i) << " homing complete." << std::endl;
                }
            }
            allDone = allDone && done[i];
        }
        if (allDone) break;
    }

    AxisPositions finalPos{};
    if (readActualPositions(finalPos)) {
        std::cout << "Homing complete. Final positions: ";
        for (size_t i = 0; i < AXIS_COUNT; ++i) {
            std::cout << axisName(i) << "=" << finalPos[i];
            if (i + 1 < AXIS_COUNT) std::cout << ", ";
        }
        std::cout << std::endl;
    } else {
        std::cout << "Homing complete." << std::endl;
    }
    return true;
}

bool AxisController::movePos(const AxisPositions& targets) {
    AxisStatuses statuses{};
    if (!readAxisStatuses(statuses)) {
        std::cout << "Function(FAS_GetAxisStatus) failed." << std::endl;
        return false;
    }

    if (!allServoOn(statuses)) {
        std::cout << "Turn on all servos before moving." << std::endl;
        return false;
    }

    AxisPositions current{};
    if (!readActualPositions(current)) {
        return false;
    }

    AxisBools hasCommand{};
    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        hasCommand[axis] = targets[axis] != current[axis];
    }
    const AxisVelocities velocities = computeVelocities(current, targets, hasCommand);

    AxisBools commanded{};
    for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
        if (!hasCommand[axis]) {
            continue;
        }
        if (FAS_MoveSingleAxisAbsPos(port_id_, slave_numbers_[axis], targets[axis],
                                     static_cast<unsigned int>(velocities[axis])) != FMM_OK) {
            std::cout << "Move command failed for axis " << axis + 1 << "."
                      << std::endl;
            for (size_t stopAxis = 0; stopAxis < AXIS_COUNT; ++stopAxis) {
                if (commanded[stopAxis]) {
                    FAS_MoveStop(port_id_, slave_numbers_[stopAxis]);
                }
            }
            return false;
        }
        commanded[axis] = true;
    }

    while (std::any_of(commanded.begin(), commanded.end(),
                       [](bool value) { return value; })) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
            if (!commanded[axis]) {
                continue;
            }
            if (FAS_GetAxisStatus(port_id_, slave_numbers_[axis],
                                  &statuses[axis].dwValue) != FMM_OK) {
                std::cout << "Failed to read motion status for axis " << axis + 1
                          << "." << std::endl;
                for (size_t stopAxis = 0; stopAxis < AXIS_COUNT; ++stopAxis) {
                    if (commanded[stopAxis]) {
                        FAS_MoveStop(port_id_, slave_numbers_[stopAxis]);
                    }
                }
                return false;
            }
            if (!statuses[axis].FFLAG_MOTIONING) {
                commanded[axis] = false;
            }
        }
    }
    return true;
}

void AxisController::recordingThread() {
    constexpr auto recordPeriod = std::chrono::milliseconds(10);
    while (recording_.load()) {
        AxisPositions positions{};
        if (readActualPositions(positions)) {
            std::lock_guard<std::mutex> lock(rec_mtx_);
            for (size_t axis = 0; axis < AXIS_COUNT; ++axis) {
                recorded_positions_[axis].push_back(positions[axis]);
            }
        }
        std::this_thread::sleep_for(recordPeriod);
    }
}

void AxisController::record() {
    if (!port_open_) {
        std::cout << "Open the controller port before recording." << std::endl;
        return;
    }
    if (recording_.load()) {
        std::cout << "Already recording." << std::endl;
        return;
    }

    clear();
    recording_.store(true);
    rec_thread_ = std::thread(&AxisController::recordingThread, this);
    std::cout << "Recording started." << std::endl;
}

void AxisController::stopRecordingThread() {
    recording_.store(false);
    if (rec_thread_.joinable()) {
        rec_thread_.join();
    }
}

void AxisController::stop() {
    if (!recording_.load()) {
        std::cout << "Not recording." << std::endl;
        return;
    }
    stopRecordingThread();
    std::cout << "Recording stopped." << std::endl;
}

void AxisController::clear() {
    std::lock_guard<std::mutex> lock(rec_mtx_);
    for (auto& axisPositions : recorded_positions_) {
        axisPositions.clear();
    }
    for (auto& axisVelocities : recorded_velocities_) {
        axisVelocities.clear();
    }
}
