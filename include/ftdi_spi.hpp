#pragma once

#include <chrono>
#include <functional>
#include <cstddef>
#include <cstdint>
#include <string>

#include "ftd2xx.h"
#include "libmpsse_spi.h"

#include "ftdi_spi_pins.hpp"
#include "shared_state.hpp"

class FtdiSpi
{
public:
    struct Config
    {
        std::uint32_t clockHz      = 1'000'000;
        std::uint8_t  latencyTimerMs = 2;
        std::uint32_t spiMode      = SPI_CONFIG_OPTION_MODE0;
        std::uint32_t channelIndex = 0;
    };

    enum class Error
    {
        Ok = 0,
        LibraryInitFailed,
        NoChannelAvailable,
        OpenFailed,
        InitFailed,
        InvalidHandle,
        InvalidArgument,
        TransferFailed,
        CloseFailed
    };

    FtdiSpi() = default;
    ~FtdiSpi();

    FtdiSpi(const FtdiSpi&) = delete;
    FtdiSpi& operator=(const FtdiSpi&) = delete;

    Error open(const Config& config);
    Error close();
    Error checkConnection();

    bool        isOpen()        const noexcept { return handle_ != nullptr; }
    const char* lastErrorText() const noexcept { return lastErrorText_.c_str(); }

    using TimingSink = std::function<void(const char*, unsigned, unsigned, size_t, FT_STATUS, double)>;
    TimingSink timingSink; // Used only by the FTDI thread; empty disables clock reads.
    Error transferEsp(EspModule& module);

    Error transferImu(ImuModule& module);

    Error imuRead(ImuModule&    module,
                  std::uint8_t  regAddr,
                  std::uint8_t* data,
                  std::size_t   len);

    Error imuWrite(ImuModule&          module,
                   std::uint8_t        regAddr,
                   const std::uint8_t* data,
                   std::size_t         len);

    Error imuInitSensorHub(ImuModule& module);

    // The same configuration split into phases for the FTDI loop: the waits fall
    // between cycles instead of blocking one. A phase only transfers (<= 11 writes).
    static std::size_t imuConfigPhaseCount();
    // Executes phase `phase`; `delayMs` = minimum time before the next phase.
    Error imuConfigPhase(ImuModule& module, std::size_t phase, unsigned& delayMs);
    // WHO_AM_I (0x0F): 0x69 LSM6DS3, 0x6A LSM6DS3TR-C. Anything else: IMU absent / unpowered.
    Error imuWhoAmI(ImuModule& module, std::uint8_t& value);
    static bool imuWhoAmIValid(std::uint8_t value) { return value == 0x69 || value == 0x6A; }

    Error imuStreamMag(ImuModule&    module,
                   std::uint8_t* data,
                   std::size_t   len);

private:
    template<class F> FT_STATUS timed(const char* operation, unsigned cs, unsigned reg, size_t bytes, F&& call) {
        if (!timingSink) return call();
        const auto start = std::chrono::steady_clock::now();
        const FT_STATUS status = call();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-start).count();
        timingSink(operation, cs, reg, bytes, status, ms);
        return status;
    }
    Error       setError(Error error, const char* text);
    static const char* ftStatusToString(FT_STATUS status);

    FT_HANDLE   handle_ = nullptr;
    Config      config_{};
    std::string lastErrorText_;
};

// ---------------------------------------------------------------------------
// C shim context for LSM6DS3 driver
// ---------------------------------------------------------------------------
struct Lsm6ds3IoContext
{
    FtdiSpi*   spi;
    ImuModule* module;

    Lsm6ds3IoContext(FtdiSpi* s, ImuModule* m) : spi(s), module(m) {}
};

extern "C"
{
    uint8_t LSM6DS3_IO_Write(void*    handle,
                             uint8_t  WriteAddr,
                             uint8_t* pBuffer,
                             uint16_t nBytesToWrite);

    uint8_t LSM6DS3_IO_Read(void*    handle,
                            uint8_t  ReadAddr,
                            uint8_t* pBuffer,
                            uint16_t nBytesToRead);
}




inline FtdiSpi::Error openRobot(FtdiSpi& spi, SharedState& state)
{
    FtdiSpi::Config cfg{};
    cfg.clockHz        = 500000;
    cfg.latencyTimerMs = 2;
    cfg.spiMode        = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
    cfg.channelIndex   = 0;

    state.esp1_neck.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS3 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
    state.esp2_eye.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS4 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
    state.imu1_skull.cs_options = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS7 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
    state.imu2_rod.cs_options   = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS6 | SPI_CONFIG_OPTION_CS_ACTIVELOW;
    state.imu3_base.cs_options  = SPI_CONFIG_OPTION_MODE0 | SPI_CONFIG_OPTION_CS_DBUS5 | SPI_CONFIG_OPTION_CS_ACTIVELOW;

    state.imu1_skull.neck_orientation = false;
    state.imu2_rod.neck_orientation = true;
    state.imu3_base.neck_orientation = false;

    return spi.open(cfg);
}
