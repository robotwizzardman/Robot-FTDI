#pragma once

#include <cstdint>

namespace hw::ftdi
{
    // FT232H / ADBUS mapping for SPI:
    // D0 - SCLK
    // D1 - MOSI
    // D2 - MISO
    // D3 - CS1 (ESP1-Neck)
    // D4 - CS2 (ESP2-Eye)
    // D5 - CS3 (IMU1-SKULL)
    // D6 - CS4 (IMU2-ROD)
    // D7 - CS5 (IMU3-BASE)

    enum class Device : std::uint8_t
    {
        Esp1Neck,
        Esp2Eye,
        Imu1Skull,
        Imu2Rod,
        Imu3Base
    };

    namespace pin
    {
        constexpr std::uint8_t Sclk = 0;
        constexpr std::uint8_t Mosi = 1;
        constexpr std::uint8_t Miso = 2;
        constexpr std::uint8_t Cs1  = 3;
        constexpr std::uint8_t Cs2  = 4;
        constexpr std::uint8_t Cs3  = 5;
        constexpr std::uint8_t Cs4  = 6;
        constexpr std::uint8_t Cs5  = 7;
    }

    constexpr std::uint8_t bit(std::uint8_t pin) noexcept
    {
        return static_cast<std::uint8_t>(1u << pin);
    }

    constexpr std::uint8_t csMask(Device device) noexcept
    {
        switch (device)
        {
            case Device::Esp1Neck:   return bit(pin::Cs1);
            case Device::Esp2Eye:    return bit(pin::Cs2);
            case Device::Imu1Skull:  return bit(pin::Cs3);
            case Device::Imu2Rod:    return bit(pin::Cs4);
            case Device::Imu3Base:   return bit(pin::Cs5);
            default:                 return 0;
        }
    }

    constexpr std::uint8_t allCsMask =
        bit(pin::Cs1) |
        bit(pin::Cs2) |
        bit(pin::Cs3) |
        bit(pin::Cs4) |
        bit(pin::Cs5);

    // D0, D1, D3..D7 jako wyjścia
    // D2 (MISO) jako wejście
    constexpr std::uint8_t directionMask =
        bit(pin::Sclk) |
        bit(pin::Mosi) |
        bit(pin::Cs1)  |
        bit(pin::Cs2)  |
        bit(pin::Cs3)  |
        bit(pin::Cs4)  |
        bit(pin::Cs5);

    // Stan spoczynkowy: wszystkie CS w stanie wysokim
    constexpr std::uint8_t idleValue = allCsMask;
}
