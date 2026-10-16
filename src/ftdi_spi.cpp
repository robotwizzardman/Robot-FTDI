#include "ftdi_spi.hpp"

#include <cstdio>
#include <cstring>
#include <vector>
#include <chrono>
#include <thread>


#ifdef __linux__
// ---------------------------------------------------------------------------
// Linux: FT232H z nieczytelnymi stringami USB
// ---------------------------------------------------------------------------
// Niektore plytki FT232H nie oddaja deskryptorow stringow USB. libftd2xx zwraca
// wtedy w FT_GetDeviceInfoList pusty wezel (Type 0, ID 0, bez opisu), wiec
// libmpsse (Mid_CheckMPSSEAvailable) liczy 0 kanalow. FT_Open(index) i
// FT_GetDeviceInfo dzialaja na tym ukladzie normalnie.
// Bez zmian w zrodlach libmpsse: podmieniamy w jej tablicy funkcji
// (varFunctionPtrLst, ftdi_infra.h) wskaznik FT_GetDeviceInfoList na wrapper,
// ktory uzupelnia puste wezly przez FT_Open/FT_GetDeviceInfo/FT_Close.

namespace
{
    // InfraFunctionPtrLst z libmpsse_linux/source/ftdi_infra.h
    // (kolejnosc pol musi sie zgadzac).
    // libmpsse laduje wlasna kopie libftd2xx przez dlopen, dlatego wrapper
    // wola tylko funkcje z tej tablicy (ta sama instancja co lista libmpsse).
    struct MpsseFunctionTable
    {
        void* p_FT_GetLibraryVersion;
        void* p_FT_GetNumChannel;
        FT_STATUS (*p_FT_GetDeviceInfoList)(FT_DEVICE_LIST_INFO_NODE*, LPDWORD);
        FT_STATUS (*p_FT_Open)(int, FT_HANDLE*);
        FT_STATUS (*p_FT_Close)(FT_HANDLE);
        void* p_FT_ResetDevice;
        void* p_FT_Purge;
        void* p_FT_SetUSBParameters;
        void* p_FT_SetChars;
        void* p_FT_SetTimeouts;
        void* p_FT_SetLatencyTimer;
        void* p_FT_GetLatencyTimer;
        void* p_FT_SetBitmode;
        void* p_FT_GetQueueStatus;
        void* p_FT_Read;
        void* p_FT_Write;
        FT_STATUS (*p_FT_GetDeviceInfo)(FT_HANDLE, FT_DEVICE*, LPDWORD, PCHAR, PCHAR, LPVOID);
    };
}

extern "C" MpsseFunctionTable varFunctionPtrLst __attribute__((weak));

namespace
{
    FT_STATUS (*originalGetDeviceInfoList)(FT_DEVICE_LIST_INFO_NODE*, LPDWORD) = nullptr;
    FT_STATUS (*originalGetDeviceInfo)(FT_HANDLE, FT_DEVICE*, LPDWORD, PCHAR, PCHAR, LPVOID) = nullptr;

    // libmpsse (Mid_GetFtDeviceType) pyta o typ razem z numerem seryjnym i opisem;
    // bez czytelnych stringow konczy sie to FT_OTHER_ERROR. Wtedy powtarzamy
    // zapytanie bez stringow i zwracamy puste stringi.
    FT_STATUS getDeviceInfoNoStrings(FT_HANDLE handle, FT_DEVICE* type, LPDWORD id, PCHAR serial, PCHAR description, LPVOID dummy)
    {
        const FT_STATUS st = originalGetDeviceInfo(handle, type, id, serial, description, dummy);
        if (st == FT_OK || (serial == nullptr && description == nullptr))
            return st;

        const FT_STATUS retrySt = originalGetDeviceInfo(handle, type, id, nullptr, nullptr, dummy);
        if (retrySt == FT_OK)
        {
            if (serial != nullptr)
                serial[0] = '\0';
            if (description != nullptr)
                description[0] = '\0';
        }
        std::fprintf(stderr, "FTDI: FT_GetDeviceInfo with strings %d, without strings %d\n", (int)st, (int)retrySt);
        return retrySt;
    }

    FT_STATUS getDeviceInfoListFilled(FT_DEVICE_LIST_INFO_NODE* list, LPDWORD numDevs)
    {
        const FT_STATUS st = originalGetDeviceInfoList(list, numDevs);
        if (st != FT_OK || list == nullptr || numDevs == nullptr)
            return st;

        for (DWORD i = 0; i < *numDevs; ++i)
        {
            FT_DEVICE_LIST_INFO_NODE& node = list[i];
            std::fprintf(stderr, "FTDI: list node %u: flags 0x%x, type %u, id 0x%08x, desc \"%s\"\n",
                         (unsigned)i, (unsigned)node.Flags, (unsigned)node.Type, (unsigned)node.ID, node.Description);
            const bool empty = node.Type == 0 && node.ID == 0 && node.Description[0] == '\0';
            const bool opened = (node.Flags & FT_FLAGS_OPENED) != 0;
            if (!empty || opened)
                continue;

            FT_HANDLE handle = nullptr;
            const FT_STATUS openSt = varFunctionPtrLst.p_FT_Open(static_cast<int>(i), &handle);
            if (openSt != FT_OK)
            {
                std::fprintf(stderr, "FTDI: empty list node %u, FT_Open failed (%d)\n", (unsigned)i, (int)openSt);
                continue;
            }

            // Bez buforow na numer seryjny i opis (jak przyklad EEPROM/read/main.c):
            // z nimi FT_GetDeviceInfo probuje czytac stringi i zwraca FT_OTHER_ERROR.
            // Dla FT232H libmpsse sprawdza tylko Type.
            FT_DEVICE type = 0;
            DWORD id = 0;
            const FT_STATUS infoSt = originalGetDeviceInfo(handle, &type, &id, nullptr, nullptr, nullptr);
            if (infoSt == FT_OK)
            {
                node.Type = type;
                node.ID = id;
            }
            varFunctionPtrLst.p_FT_Close(handle);
            std::fprintf(stderr, "FTDI: empty list node %u filled, FT_GetDeviceInfo %d, type %u, id 0x%08x\n",
                         (unsigned)i, (int)infoSt, (unsigned)type, (unsigned)id);
        }
        return st;
    }
}

static void patchMpsseDeviceList()
{
    if (&varFunctionPtrLst == nullptr)
    {
        std::fprintf(stderr, "FTDI: libmpsse varFunctionPtrLst not found, patch skipped\n");
        return;
    }
    if (varFunctionPtrLst.p_FT_GetDeviceInfoList != &getDeviceInfoListFilled)
        originalGetDeviceInfoList = varFunctionPtrLst.p_FT_GetDeviceInfoList;
    if (varFunctionPtrLst.p_FT_GetDeviceInfo != &getDeviceInfoNoStrings)
        originalGetDeviceInfo = varFunctionPtrLst.p_FT_GetDeviceInfo;
    if (originalGetDeviceInfoList == nullptr || originalGetDeviceInfo == nullptr ||
        varFunctionPtrLst.p_FT_Open == nullptr || varFunctionPtrLst.p_FT_Close == nullptr)
    {
        std::fprintf(stderr, "FTDI: libmpsse function table incomplete, patch skipped\n");
        return;
    }
    varFunctionPtrLst.p_FT_GetDeviceInfoList = &getDeviceInfoListFilled;
    varFunctionPtrLst.p_FT_GetDeviceInfo = &getDeviceInfoNoStrings;
}
#endif



// ---------------------------------------------------------------------------
// Lifecycle
// ---------------------------------------------------------------------------

FtdiSpi::~FtdiSpi()
{
    (void)close();
}

FtdiSpi::Error FtdiSpi::open(const Config& config)
{
    if (handle_ != nullptr)
        return setError(Error::InvalidHandle, "Already open");

    config_ = config;

    Init_libMPSSE();
#ifdef __linux__
    patchMpsseDeviceList();
#endif

    DWORD numChannels = 0;
    FT_STATUS st = SPI_GetNumChannels(&numChannels);
    if (st != FT_OK)
    {
        Cleanup_libMPSSE();
        return setError(Error::LibraryInitFailed, ("SPI_GetNumChannels: " + std::string(ftStatusToString(st))).c_str());
    }

    if (numChannels <= config_.channelIndex)
    {
        Cleanup_libMPSSE();
        return setError(Error::NoChannelAvailable, ("Requested channel not available (found " + std::to_string(numChannels) + " MPSSE channels)").c_str());
    }

    st = SPI_OpenChannel(config_.channelIndex, &handle_);
    if (st != FT_OK || handle_ == nullptr)
    {
        handle_ = nullptr;
        Cleanup_libMPSSE();
        return setError(Error::OpenFailed, ("SPI_OpenChannel: " + std::string(ftStatusToString(st))).c_str());
    }

    ChannelConfig cfg{};
    cfg.ClockRate     = config_.clockHz;
    cfg.LatencyTimer  = config_.latencyTimerMs;
    cfg.configOptions = config_.spiMode;
    cfg.Pin           = 0;

    st = SPI_InitChannel(handle_, &cfg);
    if (st != FT_OK)
    {
        SPI_CloseChannel(handle_);
        handle_ = nullptr;
        Cleanup_libMPSSE();
        return setError(Error::InitFailed, ("SPI_InitChannel: " + std::string(ftStatusToString(st))).c_str());
    }

    lastErrorText_.clear();
    return Error::Ok;
}

FtdiSpi::Error FtdiSpi::close()
{
    FT_STATUS st = FT_OK;

    if (handle_ != nullptr)
    {
        st = SPI_CloseChannel(handle_);
        handle_ = nullptr;
    }

    Cleanup_libMPSSE();

    if (st != FT_OK)
        return setError(Error::CloseFailed, ftStatusToString(st));

    lastErrorText_.clear();
    return Error::Ok;
}

FtdiSpi::Error FtdiSpi::checkConnection()
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    // USB device status only: no SPI transaction, GPIO write, or ESP frame.
    DWORD modemStatus = 0;
    const FT_STATUS status = FT_GetModemStatus(handle_, &modemStatus);
    if (status != FT_OK)
        return setError(Error::TransferFailed, ftStatusToString(status));
    lastErrorText_.clear();
    return Error::Ok;
}

// Original communication functions before timing instrumentation (restore as a unit).
// FtdiSpi::Error FtdiSpi::transferEsp(EspModule& module)
// {
//     if (handle_ == nullptr)
//         return setError(Error::InvalidHandle, "Not open");
// 
//     SPI_ChangeCS(handle_, module.cs_options);
//     FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX);
// 
//     // Previous version: uint8_t rx_raw[88] = {};
//     // EspRx then had no padding: the memcpy below copied only its 40 bytes.
//     // If restoring that EspRx, restore rx_raw[88] too: SPI still receives 88 bytes.
//     uint8_t rx_raw[EspRx::size()] = {};
// 
//     DWORD transferred = 0;
//     const FT_STATUS st = SPI_ReadWrite(
//         handle_,
//         rx_raw,
//         module.tx.data(),
//         static_cast<DWORD>(EspTx::size()),
//         &transferred,
//         SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
//     );
// 
//     if (st != FT_OK || transferred != static_cast<DWORD>(EspTx::size()))
//         return setError(Error::TransferFailed, ftStatusToString(st));
// 
//     // Copy the complete ESP32 frame, including its trailing padding.
//     std::memcpy(module.rx.data(), rx_raw, EspRx::size());
// 
//     return Error::Ok;
// }
// 
// FtdiSpi::Error FtdiSpi::imuRead(ImuModule&    module,
//                                 std::uint8_t  regAddr,
//                                 std::uint8_t* data,
//                                 std::size_t   len)
// {
//     if (handle_ == nullptr)
//         return setError(Error::InvalidHandle, "Not open");
// 
//     SPI_ChangeCS(handle_, module.cs_options);
//     FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX);
// 
//     uint8_t addr = static_cast<uint8_t>(regAddr | 0x80u);
//     DWORD transferred = 0;
// 
//     // send address byte with CS asserted, do not deassert after
//     FT_STATUS st = SPI_Write(
//         handle_,
//         &addr,
//         1,
//         &transferred,
//         SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE
//     );
// 
//     if (st != FT_OK || transferred != 1)
//         return setError(Error::TransferFailed, ftStatusToString(st));
// 
//     // receive data bytes, deassert CS at end
//     st = SPI_Read(
//         handle_,
//         data,
//         static_cast<DWORD>(len),
//         &transferred,
//         SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
//     );
// 
//     if (st != FT_OK || transferred != static_cast<DWORD>(len))
//         return setError(Error::TransferFailed, ftStatusToString(st));
// 
//     return Error::Ok;
// }
// 
// FtdiSpi::Error FtdiSpi::imuWrite(ImuModule&          module,
//                                  std::uint8_t        regAddr,
//                                  const std::uint8_t* data,
//                                  std::size_t         len)
// {
//     if (handle_ == nullptr)
//         return setError(Error::InvalidHandle, "Not open");
// 
//     SPI_ChangeCS(handle_, module.cs_options);
//     FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX);
// 
//     uint8_t addr = static_cast<uint8_t>(regAddr & 0x7Fu);
//     DWORD transferred = 0;
// 
//     // send address byte with CS asserted, do not deassert after
//     FT_STATUS st = SPI_Write(
//         handle_,
//         &addr,
//         1,
//         &transferred,
//         SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE
//     );
// 
//     if (st != FT_OK || transferred != 1)
//         return setError(Error::TransferFailed, ftStatusToString(st));
// 
//     // send data bytes, deassert CS at end
//     st = SPI_Write(
//         handle_,
//         const_cast<uint8_t*>(data),
//         static_cast<DWORD>(len),
//         &transferred,
//         SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
//         SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
//     );
// 
//     if (st != FT_OK || transferred != static_cast<DWORD>(len))
//         return setError(Error::TransferFailed, ftStatusToString(st));
// 
//     return Error::Ok;
// }
// 

FtdiSpi::Error FtdiSpi::transferEsp(EspModule& module)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    // The frame is complete here (header, index, commands): seal it with its CRC.
    const std::uint16_t crc = espTxCrc(module.tx);
    module.tx.crc = {{std::uint8_t(crc), std::uint8_t(crc >> 8)}};

    timed("SPI_ChangeCS", module.cs_options, 0, 0, [&] { return SPI_ChangeCS(handle_, module.cs_options); });
    timed("FT_Purge", module.cs_options, 0, 0, [&] { return FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX); });

    // Previous version: uint8_t rx_raw[88] = {};
    // EspRx then had no padding: the memcpy below copied only its 40 bytes.
    // If restoring that EspRx, restore rx_raw[88] too: SPI still receives 88 bytes.
    uint8_t rx_raw[EspRx::size()] = {};

    DWORD transferred = 0;
    const FT_STATUS st = timed("SPI_ReadWrite", module.cs_options, 0, EspTx::size(), [&] { return SPI_ReadWrite(
        handle_,
        rx_raw,
        module.tx.data(),
        static_cast<DWORD>(EspTx::size()),
        &transferred,
        SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
    ); });

    std::memcpy(module.exchange.tx.data(), module.tx.data(), EspTx::size());
    std::memcpy(module.exchange.rx.data(), rx_raw, EspRx::size());
    ++module.exchange.number;
    module.exchange.transferred=transferred;
    module.exchange.status=st;
    if (st != FT_OK || transferred != static_cast<DWORD>(EspTx::size()))
        return setError(Error::TransferFailed, ftStatusToString(st));

    // Copy the complete ESP32 frame, including its trailing padding.
    std::memcpy(module.rx.data(), rx_raw, EspRx::size());

    return Error::Ok;
}

FtdiSpi::Error FtdiSpi::imuRead(ImuModule&    module,
                                std::uint8_t  regAddr,
                                std::uint8_t* data,
                                std::size_t   len)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    timed("SPI_ChangeCS", module.cs_options, regAddr, 0, [&] { return SPI_ChangeCS(handle_, module.cs_options); });
    timed("FT_Purge", module.cs_options, regAddr, 0, [&] { return FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX); });

    uint8_t addr = static_cast<uint8_t>(regAddr | 0x80u);
    DWORD transferred = 0;

    // send address byte with CS asserted, do not deassert after
    FT_STATUS st = timed("SPI_Write", module.cs_options, regAddr, 1, [&] { return SPI_Write(
        handle_,
        &addr,
        1,
        &transferred,
        SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE
    ); });

    if (st != FT_OK || transferred != 1)
        return setError(Error::TransferFailed, ftStatusToString(st));

    // receive data bytes, deassert CS at end
    st = timed("SPI_Read", module.cs_options, regAddr, len, [&] { return SPI_Read(
        handle_,
        data,
        static_cast<DWORD>(len),
        &transferred,
        SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
    ); });

    if (st != FT_OK || transferred != static_cast<DWORD>(len))
        return setError(Error::TransferFailed, ftStatusToString(st));

    return Error::Ok;
}

FtdiSpi::Error FtdiSpi::imuWrite(ImuModule&          module,
                                 std::uint8_t        regAddr,
                                 const std::uint8_t* data,
                                 std::size_t         len)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    timed("SPI_ChangeCS", module.cs_options, regAddr, 0, [&] { return SPI_ChangeCS(handle_, module.cs_options); });
    timed("FT_Purge", module.cs_options, regAddr, 0, [&] { return FT_Purge(handle_, FT_PURGE_RX | FT_PURGE_TX); });

    uint8_t addr = static_cast<uint8_t>(regAddr & 0x7Fu);
    DWORD transferred = 0;

    // send address byte with CS asserted, do not deassert after
    FT_STATUS st = timed("SPI_Write", module.cs_options, regAddr, 1, [&] { return SPI_Write(
        handle_,
        &addr,
        1,
        &transferred,
        SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_ENABLE
    ); });

    if (st != FT_OK || transferred != 1)
        return setError(Error::TransferFailed, ftStatusToString(st));

    // send data bytes, deassert CS at end
    st = timed("SPI_Write", module.cs_options, regAddr, len, [&] { return SPI_Write(
        handle_,
        const_cast<uint8_t*>(data),
        static_cast<DWORD>(len),
        &transferred,
        SPI_TRANSFER_OPTIONS_SIZE_IN_BYTES |
        SPI_TRANSFER_OPTIONS_CHIPSELECT_DISABLE
    ); });

    if (st != FT_OK || transferred != static_cast<DWORD>(len))
        return setError(Error::TransferFailed, ftStatusToString(st));

    return Error::Ok;
}

FtdiSpi::Error FtdiSpi::transferImu(ImuModule& module)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    uint8_t buf[6] = {};

    // read gyro: OUTX_L_G = 0x22
    auto err = imuRead(module, 0x22, buf, 6);
    if (err != Error::Ok) return err;

    module.gyro_xyz = decodeImuVector(module, buf);

    // read accel: OUTX_L_XL = 0x28
    err = imuRead(module, 0x28, buf, 6);
    if (err != Error::Ok) return err;

    module.accel_xyz = decodeImuVector(module, buf);

#ifdef MAGNETOMETER_ENABLE
    // read mag from sensor hub output: SENSORHUB1_REG = 0x2E
    err = imuRead(module, 0x2E, buf, 6);
    if (err != Error::Ok) return err;

    module.mag_xyz = decodeImuVector(module, buf);
#endif

    return Error::Ok;
}
// 1: AN4650 section 6.3 (Rev 1, page 64); 0: previous robot sequence.
#ifndef ROBOT_SENSOR_HUB_AN4650
#define ROBOT_SENSOR_HUB_AN4650 0
#endif
#if ROBOT_SENSOR_HUB_AN4650
FtdiSpi::Error FtdiSpi::imuInitSensorHub(ImuModule& module)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    // Existing startup shutdown, followed by the 19 writes from AN4650.
    // Delays replace completion polling; no configuration readback is performed.
    struct Step { std::uint8_t address, value; unsigned delayMs; };
    const Step steps[] = {
        {0x10, 0x00, 0}, {0x11, 0x00, 0},
        {0x19, 0x00, 0}, {0x1A, 0x00, 20},
        {0x01, 0x80, 0}, // 1: embedded register bank
        {0x02, 0x38, 0}, // 2: LIS3MDL write address
        {0x03, 0x22, 0}, // 3: LIS3MDL CTRL_REG3
        {0x0E, 0x00, 0}, // 4: DATAWRITE_SRC_MODE_SUB_SLV0
        {0x01, 0x00, 0}, // 5: user bank
        {0x19, 0x3C, 0}, // 6: embedded functions, gyro axes enabled
        {0x1A, 0x09, 0}, // 7: internal pull-ups, I2C master, internal trigger
        {0x10, 0x80, 50},// 8: accelerometer 1.66 kHz, +/-2g
        {0x19, 0x38, 0}, // 9: embedded functions disabled
        {0x1A, 0x00, 0}, // 10: I2C master disabled
        {0x10, 0x00, 0}, // 11: accelerometer off
        {0x01, 0x80, 0}, // 12: embedded bank
        {0x02, 0x39, 0}, // 13: LIS3MDL read address
        {0x03, 0x28, 0}, // 14: literal subaddress from AN4650 (old code: 0xA8)
        {0x04, 0x06, 0}, // 15: one slave, six bytes, no decimation
        {0x01, 0x00, 5}, // 16: user bank
        {0x19, 0x3C, 0}, // 17
        {0x1A, 0x09, 0}, // 18
        {0x10, 0x80, 0}, // 19
        {0x11, 0x4C, 50} // Preserve robot gyro acquisition for debug (104 Hz, +/-2000 dps).
    };
    for (const auto& step : steps) {
        const auto result = imuWrite(module, step.address, &step.value, 1);
        if (result != Error::Ok) return result;
        if (step.delayMs)
            std::this_thread::sleep_for(std::chrono::milliseconds(step.delayMs));
    }
    return Error::Ok;
}
#else
// Original working initialization before the 40 Hz UHP / 52 Hz HP trial.
// FtdiSpi::Error FtdiSpi::imuInitSensorHub(ImuModule& module)
// {
//     if (handle_ == nullptr)
//         return setError(Error::InvalidHandle, "Not open");
// 
//     uint8_t val = 0;
//     uint8_t rb = 0;
//     Error result = Error::Ok;
// 
//     val = 0x00;
//     if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
//     if ((result = imuWrite(module, 0x11, &val, 1)) != Error::Ok) return result;
//     if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
//     if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
//     std::this_thread::sleep_for(std::chrono::milliseconds(20));
// 
//     val = 0x80; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
//     val = 0x38; if ((result = imuWrite(module, 0x02, &val, 1)) != Error::Ok) return result;
//     val = 0x22; if ((result = imuWrite(module, 0x03, &val, 1)) != Error::Ok) return result;
//     val = 0x01; if ((result = imuWrite(module, 0x04, &val, 1)) != Error::Ok) return result;
//     val = 0x00; if ((result = imuWrite(module, 0x07, &val, 1)) != Error::Ok) return result;  // 0x07 as in working code
//     val = 0x00; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
// 
//     val = 0x04; if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
//     val = 0x09; if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
//     val = 0x40; if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
//     std::this_thread::sleep_for(std::chrono::milliseconds(50));
// 
//     val = 0x80; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
//     val = 0x39; if ((result = imuWrite(module, 0x02, &val, 1)) != Error::Ok) return result;
//     val = 0xA8; if ((result = imuWrite(module, 0x03, &val, 1)) != Error::Ok) return result;
//     val = 0x06; if ((result = imuWrite(module, 0x04, &val, 1)) != Error::Ok) return result;
//     if ((result = imuRead(module, 0x02, &rb, 1)) != Error::Ok) return result;
//     if ((result = imuRead(module, 0x03, &rb, 1)) != Error::Ok) return result;
//     if ((result = imuRead(module, 0x04, &rb, 1)) != Error::Ok) return result;
//     val = 0x00; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
//     std::this_thread::sleep_for(std::chrono::milliseconds(5));
// 
//     val = 0x04; if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
//     val = 0x09; if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
//     val = 0x40; if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
//     val = 0x4C; if ((result = imuWrite(module, 0x11, &val, 1)) != Error::Ok) return result;
//     std::this_thread::sleep_for(std::chrono::milliseconds(50));
//     if ((result = imuRead(module, 0x19, &rb, 1)) != Error::Ok) return result;
//     if ((result = imuRead(module, 0x1A, &rb, 1)) != Error::Ok) return result;
//     if ((result = imuRead(module, 0x10, &rb, 1)) != Error::Ok) return result;
// 
//     return Error::Ok;
// }
// End of original initialization.
FtdiSpi::Error FtdiSpi::imuInitSensorHub(ImuModule& module)
{
    if (handle_ == nullptr)
        return setError(Error::InvalidHandle, "Not open");

    // IMU HP trial: keep confirmed 52 Hz and working magnetometer setup.
    // Set all three switches false to restore the previous initialization writes.
    constexpr bool imu52Hz = true;
    constexpr bool imuHighPerformance = true;
    constexpr bool magExtraWrite = true;
    const uint8_t accelOdr = imu52Hz ? 0x30 : 0x40; // 52 / 104 Hz, +/-2g
    const uint8_t gyroOdr = imu52Hz ? 0x3C : 0x4C; // 52 / 104 Hz, +/-2000 dps
    uint8_t val = 0;
    uint8_t rb = 0;
    Error result = Error::Ok;

    val = 0x00;
    if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
    if ((result = imuWrite(module, 0x11, &val, 1)) != Error::Ok) return result;
    if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
    if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    if (imuHighPerformance) {
        // CTRL6_C.XL_HM_MODE=0, CTRL7_G.G_HM_MODE=0: high performance.
        // Other bits remain at their existing reset settings; no readback added.
        val = 0x00;
        if ((result = imuWrite(module, 0x15, &val, 1)) != Error::Ok) return result;
        if ((result = imuWrite(module, 0x16, &val, 1)) != Error::Ok) return result;
    }

    val = 0x80; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
    val = 0x38; if ((result = imuWrite(module, 0x02, &val, 1)) != Error::Ok) return result;
    val = 0x22; if ((result = imuWrite(module, 0x03, &val, 1)) != Error::Ok) return result;
    val = 0x01; if ((result = imuWrite(module, 0x04, &val, 1)) != Error::Ok) return result;
    val = 0x00; if ((result = imuWrite(module, 0x07, &val, 1)) != Error::Ok) return result;  // 0x07 as in working code
    val = 0x00; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;

    val = 0x04; if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
    val = 0x09; if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
    val = accelOdr; if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    if (magExtraWrite) {
        // Extend the existing active-hub sequence; no extra master/IMU stop-start.
        // Sensor-hub address/data registers are needed to reach LIS3MDL over I2C.
        struct MagSetting { uint8_t address, value; };
        const MagSetting settings[] = {
            {0x20, 0x78}, // LIS3MDL CTRL_REG1: XY UHP, agreed 40 Hz
            {0x23, 0x0C}  // LIS3MDL CTRL_REG4: Z UHP, little endian
        };
        for (const auto& setting : settings) {
            val = 0x80;
            if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
            if ((result = imuWrite(module, 0x03, &setting.address, 1)) != Error::Ok) return result;
            if ((result = imuWrite(module, 0x0E, &setting.value, 1)) != Error::Ok) return result;
            val = 0x00;
            if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    val = 0x80; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
    val = 0x39; if ((result = imuWrite(module, 0x02, &val, 1)) != Error::Ok) return result;
    if (magExtraWrite) {
        // Read mode is selected first: clearing the payload cannot write zero to CTRL_REG4.
        // Preserve the zero payload expected by the original startup on next Online.
        val = 0x00;
        if ((result = imuWrite(module, 0x0E, &val, 1)) != Error::Ok) return result;
    }
    val = 0xA8; if ((result = imuWrite(module, 0x03, &val, 1)) != Error::Ok) return result;
    val = 0x06; if ((result = imuWrite(module, 0x04, &val, 1)) != Error::Ok) return result;
    if ((result = imuRead(module, 0x02, &rb, 1)) != Error::Ok) return result;
    if ((result = imuRead(module, 0x03, &rb, 1)) != Error::Ok) return result;
    if ((result = imuRead(module, 0x04, &rb, 1)) != Error::Ok) return result;
    val = 0x00; if ((result = imuWrite(module, 0x01, &val, 1)) != Error::Ok) return result;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    val = 0x04; if ((result = imuWrite(module, 0x19, &val, 1)) != Error::Ok) return result;
    val = 0x09; if ((result = imuWrite(module, 0x1A, &val, 1)) != Error::Ok) return result;
    val = accelOdr; if ((result = imuWrite(module, 0x10, &val, 1)) != Error::Ok) return result;
    val = gyroOdr; if ((result = imuWrite(module, 0x11, &val, 1)) != Error::Ok) return result;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if ((result = imuRead(module, 0x19, &rb, 1)) != Error::Ok) return result;
    if ((result = imuRead(module, 0x1A, &rb, 1)) != Error::Ok) return result;
    if ((result = imuRead(module, 0x10, &rb, 1)) != Error::Ok) return result;

    return Error::Ok;
}
#endif
// ---------------------------------------------------------------------------
// Error helpers
// ---------------------------------------------------------------------------

FtdiSpi::Error FtdiSpi::setError(Error error, const char* text)
{
    lastErrorText_ = text ? text : "Unknown error";
    return error;
}

const char* FtdiSpi::ftStatusToString(FT_STATUS status)
{
    switch (status)
    {
        case FT_OK:                          return "FT_OK";
        case FT_INVALID_HANDLE:              return "FT_INVALID_HANDLE";
        case FT_DEVICE_NOT_FOUND:            return "FT_DEVICE_NOT_FOUND";
        case FT_DEVICE_NOT_OPENED:           return "FT_DEVICE_NOT_OPENED";
        case FT_IO_ERROR:                    return "FT_IO_ERROR";
        case FT_INSUFFICIENT_RESOURCES:      return "FT_INSUFFICIENT_RESOURCES";
        case FT_INVALID_PARAMETER:           return "FT_INVALID_PARAMETER";
        case FT_INVALID_BAUD_RATE:           return "FT_INVALID_BAUD_RATE";
        case FT_DEVICE_NOT_OPENED_FOR_ERASE: return "FT_DEVICE_NOT_OPENED_FOR_ERASE";
        case FT_DEVICE_NOT_OPENED_FOR_WRITE: return "FT_DEVICE_NOT_OPENED_FOR_WRITE";
        case FT_FAILED_TO_WRITE_DEVICE:      return "FT_FAILED_TO_WRITE_DEVICE";
        case FT_EEPROM_READ_FAILED:          return "FT_EEPROM_READ_FAILED";
        case FT_EEPROM_WRITE_FAILED:         return "FT_EEPROM_WRITE_FAILED";
        case FT_EEPROM_ERASE_FAILED:         return "FT_EEPROM_ERASE_FAILED";
        case FT_EEPROM_NOT_PRESENT:          return "FT_EEPROM_NOT_PRESENT";
        case FT_EEPROM_NOT_PROGRAMMED:       return "FT_EEPROM_NOT_PROGRAMMED";
        case FT_INVALID_ARGS:                return "FT_INVALID_ARGS";
        case FT_NOT_SUPPORTED:               return "FT_NOT_SUPPORTED";
        case FT_OTHER_ERROR:                 return "FT_OTHER_ERROR";
        default:                             return "FT_STATUS_UNKNOWN";
    }
}

// ---------------------------------------------------------------------------
// C shims for LSM6DS3 driver
// ---------------------------------------------------------------------------

extern "C"
uint8_t LSM6DS3_IO_Write(void*    handle,
                         uint8_t  WriteAddr,
                         uint8_t* pBuffer,
                         uint16_t nBytesToWrite)
{
    auto* ctx = static_cast<Lsm6ds3IoContext*>(handle);
    if (!ctx || !ctx->spi || !ctx->module || !pBuffer || nBytesToWrite == 0)
        return 1;

    const auto err = ctx->spi->imuWrite(*ctx->module, WriteAddr, pBuffer, nBytesToWrite);
    return (err == FtdiSpi::Error::Ok) ? 0 : 1;
}

extern "C"
uint8_t LSM6DS3_IO_Read(void*    handle,
                        uint8_t  ReadAddr,
                        uint8_t* pBuffer,
                        uint16_t nBytesToRead)
{
    auto* ctx = static_cast<Lsm6ds3IoContext*>(handle);
    if (!ctx || !ctx->spi || !ctx->module || !pBuffer || nBytesToRead == 0)
        return 1;

    const auto err = ctx->spi->imuRead(*ctx->module, ReadAddr, pBuffer, nBytesToRead);
    return (err == FtdiSpi::Error::Ok) ? 0 : 1;
}



