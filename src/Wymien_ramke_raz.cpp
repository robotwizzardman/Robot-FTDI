#define wymien_ramke_raz
#ifndef wymien_ramke_raz



#include <iostream>
#include <iomanip>
#include <vector>
#include <cstdint>

#include "ftd2xx.h"
#include "libmpsse_spi.h"
#include "shared_state.hpp"

int main()
{
    FT_HANDLE handle = nullptr;

    ChannelConfig cfg{};
    cfg.ClockRate = 1000000;
    cfg.LatencyTimer = 2;

    cfg.configOptions =
        SPI_CONFIG_OPTION_MODE0 |
        SPI_CONFIG_OPTION_CS_DBUS4; // <- eye

    FT_STATUS st;

    Init_libMPSSE();
    
    st = SPI_OpenChannel(0, &handle);
    if (st != FT_OK)
    {
        std::cout << "SPI_OpenChannel failed\n";
        return 1;
    }

    st = SPI_InitChannel(handle, &cfg);
    if (st != FT_OK)
    {
        std::cout << "SPI_InitChannel failed\n";
        return 1;
    }

    std::vector<uint8_t> tx(88, 0);
    std::vector<uint8_t> rx(88, 0);

    EspModule state = {};
    state.tx.servo = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    state.tx.motor = {-10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    state.tx.led   = {0.0f, 0.0f, 0.0f, 0.0f};
    state.tx.flags = {1, 2, 3, 4, 5, 6, 7, 8};


  DWORD transferred = 0; 

    // assert CS manually
FT_WriteGPIO(handle, 0xFB, 0xF0); // D3 low = CS assert

st = SPI_ReadWrite(
    handle,
    state.rx.data(),
    state.tx.data(),
    88,
    &transferred,
    SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
    SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE  // we manage CS
);


std::cout << "Write status=" << st << " transferred=" << transferred << '\n';

// deassert CS
FT_WriteGPIO(handle, 0xFB, 0xF8);

    if (st != FT_OK)
    {
        std::cout << "SPI_ReadWrite failed\n";
        return 1;
    }

    std::cout << "received:\n";

    std::cout << "\nReceived encoder values:\n";
    for (std::size_t i = 0; i < state.rx.encoder.size(); ++i)
        std::cout << "encoder[" << i << "] = " << state.rx.encoder[i] << '\n';

    std::cout << "\nReceived analog values:\n";
    for (std::size_t i = 0; i < state.rx.analog.size(); ++i)
        std::cout << "analog[" << i << "] = " << state.rx.analog[i] << '\n';

    std::cout << "\nReceived flags:\n";
    for (std::size_t i = 0; i < state.rx.flags.size(); ++i)
        std::cout << "flags[" << i << "] = "
                  << static_cast<int>(state.rx.flags[i]) << '\n';

    std::cout << std::dec << '\n';

    SPI_CloseChannel(handle);
    Cleanup_libMPSSE();

    while(true){}

    return 0;
}
#endif