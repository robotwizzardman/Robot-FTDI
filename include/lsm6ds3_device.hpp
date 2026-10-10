#pragma once

#include <cstdint>
#include <array>
#include <cmath>
#include <chrono>
#include <thread>

#include <glm/glm.hpp>

#include "LSM6DS3_ACC_GYRO_Driver.h"
#include "ftdi_spi.hpp"

class Lsm6ds3Device
{
public:
    struct Config
    {
        float alpha       = 0.98f;
        float gyro_scale  = 0.070f;      // mdps/LSB for ±500dps
        float accel_scale = 0.000061f;   // g/LSB for ±2g

#ifdef MAGNETOMETER_ENABLE
        float     mag_scale  = 1.0f / 6842.0f;  // LSB to gauss at ±4 gauss
        glm::vec3 mag_offset = glm::vec3(0.0f);  // hard iron offset in gauss
        glm::mat3 mag_matrix = glm::mat3(1.0f);  // soft iron correction matrix
#endif
    };

    Lsm6ds3Device(FtdiSpi& spi, ImuModule& module, const Config& config = Config{})
        : ctx_(&spi, &module)
        , cfg_(config)
    {}

    bool init()
    {
        // -------------------------------------------------------------------
        // 1. Verify WHO_AM_I
        // -------------------------------------------------------------------
        uint8_t id = 0;
        if (LSM6DS3TRC_ACC_GYRO_R_WHO_AM_I(&ctx_, &id) == MEMS_ERROR || id != 0x6A)
            return false;

        // -------------------------------------------------------------------
        // 2. Reset device
        // -------------------------------------------------------------------
        uint8_t val = 0x01;
        if (LSM6DS3TRC_ACC_GYRO_W_SW_RESET(&ctx_, LSM6DS3TRC_ACC_GYRO_SW_RESET_RESET_DEVICE) == MEMS_ERROR)
            return false;

        do {
            LSM6DS3TRC_ACC_GYRO_R_SW_RESET(&ctx_, (LSM6DS3TRC_ACC_GYRO_SW_RESET_t*)&val);
        } while (val != LSM6DS3TRC_ACC_GYRO_SW_RESET_NORMAL_MODE);

        // -------------------------------------------------------------------
        // 3. Accelerometer — 833Hz ODR, ±2g, LPF2 at ~26Hz
        // -------------------------------------------------------------------
        if (LSM6DS3TRC_ACC_GYRO_W_ODR_XL(&ctx_, LSM6DS3TRC_ACC_GYRO_ODR_XL_833Hz) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_FS_XL(&ctx_, LSM6DS3TRC_ACC_GYRO_FS_XL_2g) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_LowPassOnOutput_XL(&ctx_, LSM6DS3TRC_ACC_GYRO_LPF2_XL_ENABLE) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_HPCF_XL(&ctx_, LSM6DS3TRC_ACC_GYRO_HPCF_XL_DIV400) == MEMS_ERROR)
            return false;

        // -------------------------------------------------------------------
        // 4. Gyroscope — 833Hz ODR, ±500dps, LPF1 lowest bandwidth
        // -------------------------------------------------------------------
        if (LSM6DS3TRC_ACC_GYRO_W_ODR_G(&ctx_, LSM6DS3TRC_ACC_GYRO_ODR_G_833Hz) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_FS_G(&ctx_, LSM6DS3TRC_ACC_GYRO_FS_G_500dps) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_LowPassFilter_G(&ctx_, LSM6DS3TRC_ACC_GYRO_LP_G_ENABLE) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_BW_SEL_G(&ctx_, LSM6DS3TRC_ACC_GYRO_BW_SEL_G_1stDivision) == MEMS_ERROR)
            return false;

#ifdef MAGNETOMETER_ENABLE
        // -------------------------------------------------------------------
        // 5. Sensor hub — configure LIS3MDL as slave 0
        //    LIS3MDL I2C address: 0x1C (write: 0x38, read: 0x39)
        //    Read 6 bytes from OUT_X_L (0x28) with auto-increment (0xA8)
        // -------------------------------------------------------------------

        // enable sensor hub I2C pull-ups
        if (LSM6DS3TRC_ACC_GYRO_W_PULL_UP_EN(&ctx_, LSM6DS3TRC_ACC_GYRO_PULL_UP_EN_ENABLE) == MEMS_ERROR)
            return false;

        // write LIS3MDL CTRL_REG1 via sensor hub to enable continuous mode
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_I2C_Addr_0(&ctx_, 0x38) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_SubReg_Addr_0(&ctx_, 0x22) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_NumOf_Reg_To_Wr_0(&ctx_, 1) == MEMS_ERROR)
            return false;
        val = 0xFC;  // TEMP_EN=1, OM=11, DO=111, FAST_ODR=1
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_Datawrite_Src_Mode_Sub_Slv_0(&ctx_, val) == MEMS_ERROR)
            return false;

        // enable sensor hub to trigger the write
        if (LSM6DS3TRC_ACC_GYRO_W_I2C_MASTER_Enable(&ctx_, LSM6DS3TRC_ACC_GYRO_MASTER_ON_ENABLE) == MEMS_ERROR)
            return false;

        // wait for write to complete
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // verify LIS3MDL responded
        uint8_t hub_status = 0;
        LSM6DS3TRC_ACC_GYRO_R_SENS_HUB_END_OP(&ctx_, (LSM6DS3TRC_ACC_GYRO_SENS_HUB_END_OP_t*)&hub_status);
        if (hub_status != LSM6DS3TRC_ACC_GYRO_SENS_HUB_END_OP_COMPLETED)
            return false;

        // reconfigure slave 0 for continuous read
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_I2C_Addr_0(&ctx_, 0x39) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_SubReg_Addr_0(&ctx_, 0xA8) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_SensorHub_Num_Reg_0(&ctx_, 6) == MEMS_ERROR)
            return false;

        // enable sensor hub function in CTRL10_C
        if (LSM6DS3TRC_ACC_GYRO_W_TIMER_EN(&ctx_, LSM6DS3TRC_ACC_GYRO_TIMER_EN_ENABLED) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_PEDO_EN(&ctx_, LSM6DS3TRC_ACC_GYRO_PEDO_EN_DISABLED) == MEMS_ERROR)
            return false;
        if (LSM6DS3TRC_ACC_GYRO_W_FUNC_EN(&ctx_, LSM6DS3TRC_ACC_GYRO_FUNC_EN_ENABLED) == MEMS_ERROR)
            return false;

#endif // MAGNETOMETER_ENABLE

        return true;
    }

#ifdef MAGNETOMETER_ENABLE
    // Apply hard iron and soft iron calibration to raw mag reading
    // Returns calibrated mag vector in gauss
    glm::vec3 calibrateMag(const std::array<std::int32_t, 3>& raw) const
    {
        // scale to gauss
        glm::vec3 m(
            raw[0] * cfg_.mag_scale,
            raw[1] * cfg_.mag_scale,
            raw[2] * cfg_.mag_scale
        );

        // subtract hard iron offset
        m -= cfg_.mag_offset;

        // apply soft iron correction matrix
        m = cfg_.mag_matrix * m;

        return m;
    }

    // Compute yaw from calibrated mag vector and current roll/pitch
    float computeYaw(const glm::vec3& mag) const
    {
        // tilt-compensated yaw using current roll and pitch
        const float roll_rad  = roll_  * float(M_PI) / 180.0f;
        const float pitch_rad = pitch_ * float(M_PI) / 180.0f;

        // rotate mag vector to compensate for tilt
        const float mx = mag.x * std::cos(pitch_rad)
                       + mag.y * std::sin(roll_rad) * std::sin(pitch_rad)
                       + mag.z * std::cos(roll_rad) * std::sin(pitch_rad);

        const float my = mag.y * std::cos(roll_rad)
                       - mag.z * std::sin(roll_rad);

        return std::atan2(-my, mx) * 180.0f / float(M_PI);
    }
#endif

    void updateFilter(float dt)
    {
        const float gx = ctx_.module->gyro_xyz[0]  * cfg_.gyro_scale;
        const float gy = ctx_.module->gyro_xyz[1]  * cfg_.gyro_scale;

        const float ax = ctx_.module->accel_xyz[0] * cfg_.accel_scale;
        const float ay = ctx_.module->accel_xyz[1] * cfg_.accel_scale;
        const float az = ctx_.module->accel_xyz[2] * cfg_.accel_scale;

        const float accelRoll  = std::atan2(ay, az) * 180.0f / float(M_PI);
        const float accelPitch = std::atan2(-ax, std::sqrt(ay*ay + az*az)) * 180.0f / float(M_PI);

        roll_  = cfg_.alpha * (roll_  + gx * dt) + (1.0f - cfg_.alpha) * accelRoll;
        pitch_ = cfg_.alpha * (pitch_ + gy * dt) + (1.0f - cfg_.alpha) * accelPitch;

#ifdef MAGNETOMETER_ENABLE
        // update yaw using tilt-compensated magnetometer
        const glm::vec3 mag_cal = calibrateMag(ctx_.module->mag_xyz);
        yaw_ = cfg_.alpha * (yaw_ + ctx_.module->gyro_xyz[2] * cfg_.gyro_scale * dt)
             + (1.0f - cfg_.alpha) * computeYaw(mag_cal);
#endif
    }

    float roll()  const { return roll_; }
    float pitch() const { return pitch_; }
#ifdef MAGNETOMETER_ENABLE
    float yaw()   const { return yaw_; }
#endif

    // Returns orientation as a glm vec3 (roll, pitch, yaw) in degrees
    glm::vec3 orientation() const
    {
#ifdef MAGNETOMETER_ENABLE
        return glm::vec3(roll_, pitch_, yaw_);
#else
        return glm::vec3(roll_, pitch_, 0.0f);
#endif
    }

private:
    Lsm6ds3IoContext ctx_;
    Config           cfg_;
    float            roll_  = 0.0f;
    float            pitch_ = 0.0f;
#ifdef MAGNETOMETER_ENABLE
    float            yaw_   = 0.0f;
#endif
};