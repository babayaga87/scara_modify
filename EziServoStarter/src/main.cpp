#include "DriverConnection.h"

int main()
{
    constexpr wchar_t port[] = L"ttyUSB0";
    constexpr unsigned int baudRate = 115200;
    constexpr int portId = 0;

    if (!Connect(port, baudRate, portId))
    {
        return 1;
    }

    FAS_Close(static_cast<unsigned char>(portId));
    return 0;
}