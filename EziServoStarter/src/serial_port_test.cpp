#include "serial_controller.h"

#include <iostream>

int main() {
    constexpr int kBaudRate = 115200;
    const std::string device = "/dev/ttyUSB0";

    SerialController serial;
    if (!serial.openPort(device, kBaudRate)) {
        std::cerr << "Cannot open " << device << ": "
                  << serial.lastError() << std::endl;
        return 1;
    }

    std::cout << "Port " << device << " opened; baud rate "
              << kBaudRate << " verified." << std::endl;
    serial.closePort();
    return 0;
}
