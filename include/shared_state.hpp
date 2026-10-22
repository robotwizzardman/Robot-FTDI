#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

// =========================================================
// ESP32
// =========================================================

constexpr int SERVO_COUNT   = 8;
constexpr int MOTOR_COUNT   = 8;
constexpr int ENCODER_COUNT = 6;
constexpr int ANALOG_COUNT  = 2;
constexpr int FLAGS_COUNT   = 8;
constexpr int LED_COUNT     = 4;

// struct EspTx
// {
//     std::array<std::uint8_t, FLAGS_COUNT> flags{};
//     std::array<float, SERVO_COUNT> servo{};
//     std::array<float, MOTOR_COUNT> motor{};
//     std::array<float, LED_COUNT> led{};
//     uint8_t*       data()       { return reinterpret_cast<uint8_t*>(this); }
//     const uint8_t* data() const { return reinterpret_cast<const uint8_t*>(this); }
//     static constexpr size_t size() { return sizeof(EspTx); }
// };

// Previous PC wire layout, before alignment with the supplied ESP firmware:
// EspTx had the same float arrays and methods, but its first eight bytes were:
//     uint8_t dma_dummy{};        // byte 0
//     uint8_t cmd_zero{};         // byte 1
//     uint8_t cmd_jog_fwd{};      // byte 2
//     uint8_t cmd_jog_bwd{};      // byte 3
//     uint8_t cmd_set_max{};      // byte 4
//     uint8_t cmd_set_min{};      // byte 5
//     uint8_t cmd_clear_limits{}; // byte 6
//     uint8_t reserved{};         // byte 7
// EspRx contained flags, encoder and analog only (40 bytes), without padding.
// transferEsp received 88 bytes into rx_raw[88], then copied EspRx::size() (40).
// To restore that layout, also restore the fixed 88-byte receive buffer and
// adjust the layout assertions below. It does NOT match the supplied ESP frame.
struct EspTx
{
    uint8_t dma_dummy{};         // byte 0 — sacrificed by DMA
    uint8_t cmd_zero{};          // byte 1
    uint8_t cmd_jog{};          // byte 2 — bypass PI; signed motor command
    std::array<uint8_t,2> crc{};  // bytes 3-4: CRC-16 of the fields the PC sets, low byte first
    uint8_t requests{};        // byte 5: system request bits
    uint8_t requests_check{};  // byte 6: requests XOR 0x7F; bit 7 is zero
    uint8_t sequence{};        // byte 7: FF..00, then repeating 7F..00
    std::array<float, SERVO_COUNT> servo{};
    std::array<float, MOTOR_COUNT> motor{};
    std::array<float, LED_COUNT> led{};
    uint8_t*       data()       { return reinterpret_cast<uint8_t*>(this); }
    const uint8_t* data() const { return reinterpret_cast<const uint8_t*>(this); }
    static constexpr size_t size() { return sizeof(EspTx); }
};

struct EspRx
{
    std::array<std::uint8_t, FLAGS_COUNT> flags{};
    std::array<float, ENCODER_COUNT> encoder{};
    std::array<float, ANALOG_COUNT> analog{};
    std::uint8_t reset_reason = 0;            // byte 40: esp_reset_reason() of the current ESP start
    std::uint8_t unexpected_reset_reason = 0; // byte 41: last start not caused by RESET from the PC
    std::array<std::uint8_t, 46> padding{};
    uint8_t*       data()       { return reinterpret_cast<uint8_t*>(this); }
    const uint8_t* data() const { return reinterpret_cast<const uint8_t*>(this); }
    static constexpr size_t size() { return sizeof(EspRx); }
};

// Wire layout must match ESP32 SpiRxFrame / SpiTxFrame exactly.
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
              "ESP protocol requires IEEE-754 float32");
static_assert(std::is_standard_layout<EspTx>::value && std::is_trivially_copyable<EspTx>::value);
static_assert(std::is_standard_layout<EspRx>::value && std::is_trivially_copyable<EspRx>::value);
static_assert(sizeof(EspTx) == 88 && sizeof(EspRx) == 88, "ESP frames must be 88 bytes");
static_assert(offsetof(EspTx, dma_dummy) == 0 && offsetof(EspTx, cmd_zero) == 1);
static_assert(offsetof(EspTx, cmd_jog) == 2 && offsetof(EspTx, crc) == 3);
static_assert(offsetof(EspTx, requests) == 5);
static_assert(offsetof(EspTx, requests_check) == 6 && offsetof(EspTx, sequence) == 7);
static_assert(offsetof(EspTx, servo) == 8 && offsetof(EspTx, motor) == 40 && offsetof(EspTx, led) == 72);
static_assert(offsetof(EspRx, flags) == 0 && offsetof(EspRx, encoder) == 8);
static_assert(offsetof(EspRx, analog) == 32 && offsetof(EspRx, reset_reason) == 40 && offsetof(EspRx, padding) == 42);

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Identical copy in the ESP firmware (spi_init.cpp).
inline std::uint16_t crc16Update(std::uint16_t crc, const std::uint8_t* data, std::size_t len)
{
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= std::uint16_t(data[i]) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000) ? std::uint16_t((crc << 1) ^ 0x1021) : std::uint16_t(crc << 1);
    }
    return crc;
}
// PC -> ESP: only the fields the PC sets: cmd_zero, cmd_jog (bytes 1-2) and
// requests .. motor (bytes 5-71). Excluded: DMA dummy, the CRC itself, led.
inline std::uint16_t espTxCrc(const EspTx& tx)
{
    std::uint16_t crc = 0xFFFF;
    crc = crc16Update(crc, tx.data() + offsetof(EspTx, cmd_zero), 2);
    crc = crc16Update(crc, tx.data() + offsetof(EspTx, requests), offsetof(EspTx, led) - offsetof(EspTx, requests));
    return crc;
}
// ESP -> PC: status pair and index (bytes 0-2), ZERO acknowledgment and warning pair
// (bytes 5-7), encoders, analog angles and reset reasons (bytes 8-41). The CRC itself is in flags[3..4],
// low byte first.
inline bool espRxCrcValid(const EspRx& rx)
{
    std::uint16_t crc = crc16Update(0xFFFF, rx.data(), 3);
    crc = crc16Update(crc, rx.data() + 5, 3);
    crc = crc16Update(crc, rx.data() + offsetof(EspRx, encoder), offsetof(EspRx, padding) - offsetof(EspRx, encoder));
    return rx.flags[3] == std::uint8_t(crc) && rx.flags[4] == std::uint8_t(crc >> 8);
}

// Diagnostic copy only; this structure is never sent over SPI.
struct EspExchange {
    std::array<uint8_t,88> tx{}, rx{};
    std::uint64_t number=0;
    std::uint32_t transferred=0, status=0;
};
struct EspModule
{
    EspTx tx{};
    EspRx rx{}; 
    uint32_t cs_options{};  
    EspExchange exchange{};
};

// =========================================================
// IMU
// =========================================================

struct ImuModule
{
    // Decoded counts in robot axes; int32 also represents negated INT16_MIN.
    std::array<std::int32_t, 3> accel_xyz{};
    std::array<std::int32_t, 3> gyro_xyz{};
#ifdef MAGNETOMETER_ENABLE
    std::array<std::int32_t, 3> mag_xyz{};
    std::array<std::int32_t, 3> mag_prev{};
    int                         mag_stall_count = 0;
#endif
    uint32_t cs_options{};
    bool neck_orientation = false;
};

inline std::array<std::int32_t, 3> decodeImuVector(const ImuModule& module, const std::uint8_t* bytes)
{
    std::array<std::int32_t, 3> sensor{};
    for (int axis = 0; axis < 3; ++axis) {
        const unsigned word = unsigned(bytes[2 * axis]) | (unsigned(bytes[2 * axis + 1]) << 8);
        sensor[axis] = word < 32768 ? int(word) : int(word) - 65536;
    }
    if (module.neck_orientation) return {{-sensor[2], sensor[1], sensor[0]}};
    return sensor;
}

// =========================================================
// Shared state
// =========================================================

struct SharedState
{
    EspModule esp1_neck{};
    EspModule esp2_eye{};

    ImuModule imu1_skull{};
    ImuModule imu2_rod{};
    ImuModule imu3_base{};
};


