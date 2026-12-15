#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <array>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <thread>
#include <mutex>

#include "ftdi_spi.hpp"
#include "shared_state.hpp"
#include "mouth_geometry.hpp"

// ============================================================
// Neck geometry — attachment points in mm
// Origin at centre of bottom joint
// ============================================================

constexpr std::array<glm::vec3, 6> NECK_BASE = {{
    {  40.026f,  40.958f,  0.0f },  // A1
    {  40.026f, -40.958f,  0.0f },  // A2
    { -39.964f,  40.958f,  0.0f },  // A3
    { -39.964f, -40.958f,  0.0f },  // A4
    { -40.005f,   6.938f,  0.0f },  // A5
    { -40.005f,  -6.938f,  0.0f },  // A6
}};

constexpr std::array<glm::vec3, 6> NECK_HEAD = {{
    {  37.054f,   4.984f,  107.0f },  // B1
    {  37.054f,  -4.984f,  107.0f },  // B2
    {  37.054f,  40.989f,  107.0f },  // B3
    {  37.054f, -40.989f,  107.0f },  // B4
    { -42.334f,  19.934f,  107.0f },  // B5
    { -42.334f, -19.934f,  107.0f },  // B6
}};

constexpr glm::vec3 NECK_JOINT1_POS = { 0.0f, 0.0f,   0.0f };
constexpr glm::vec3 NECK_JOINT2_POS = { 0.0f, 0.0f, 107.0f };

// ============================================================
// Joint limits — degrees / mm
// ============================================================

constexpr float  NECK_JOINT_LIMIT   = 30.0f;
constexpr float  SERVO_LIMIT        = 45.0f;
constexpr double LIP_LIMIT          = 30.0;
constexpr float  EYE_LIMIT          = 90.0f;
constexpr double JAW_PITCH_LIMIT    = 30.0;
constexpr double JAW_SLIDE_LIMIT    = 20.0;

// ============================================================
// Tensioning parameters
// ============================================================

constexpr std::array<float, 8> TENSION_K = {{
    700.0f, 700.0f, 700.0f, 700.0f,
    700.0f, 700.0f, 700.0f, 700.0f
}};

constexpr std::array<float, 8> SLACK_K = {{
    660.0f, 660.0f, 660.0f, 660.0f,
    660.0f, 660.0f, 660.0f, 660.0f
}};

// ============================================================
// Eye calibration constants
// ============================================================

constexpr float EYE_CALIBRATION_CURRENT = 750.0f;
constexpr int   EYE_CALIBRATION_MS      = 4000;
constexpr int   EYE_CALIBRATION_PAUSE   = 1000;
constexpr int   EYE_CALIBRATION_FRAME   = 33;

// ============================================================
// Motion planner constants
// ============================================================

constexpr double MOTION_MAX_SPEED = 500.0;  // motor units per second
constexpr int    MOTION_FRAME_MS  = 33;     // ~30Hz

// ============================================================
// Kinematic state structs
// ============================================================

struct EyeState
{
    double yaw = 0.0;
};

struct JawState
{
    double pitch = 0.0;
    double slide_left = 0.0;
    double slide_right = 0.0;
};

struct CornerState
{
    double x = 0.0;
    double y = 0.0;
};

struct RobotState
{
    // neck joints — roll, pitch, yaw in degrees
    glm::dvec3 neck_bottom = glm::dvec3(0.0);
    glm::dvec3 neck_top    = glm::dvec3(0.0);

    // eyes — inputs
    EyeState eye_left{};
    EyeState eye_right{};
    double   eye_pitch = 0.0;  // shared between both eyes

    // jaw — inputs
    JawState jaw{};

    // lips — inputs
    double lip_left_up    = 0.0;
    double lip_left_down  = 0.0;
    double lip_right_up   = 0.0;
    double lip_right_down = 0.0;

    // corners — inputs
    CornerState corner_left{};
    CornerState corner_right{};

    // neck string outputs
    std::array<double, 6> motor_neck = {};

    // mouth servo outputs
    double servo_lip_left_up    = 0.0;
    double servo_lip_left_down  = 0.0;
    double servo_lip_right_up   = 0.0;
    double servo_lip_right_down = 0.0;
    double servo_corner_left_a  = 0.0;
    double servo_corner_left_b  = 0.0;
    double servo_corner_right_a = 0.0;
    double servo_corner_right_b = 0.0;
    bool   mouth_reachable      = true;

    // jaw outputs
    double servo_jaw_pitch  = 0.0;
    double motor_jaw_left   = 0.0;
    double motor_jaw_right  = 0.0;
    bool   jaw_reachable    = true;

    // eye outputs
    double motor_eye_left_yaw   = 0.0;
    double motor_eye_right_yaw  = 0.0;
    double motor_eye_pitch      = 0.0;  // common pitch for both eyes
};

// ============================================================
// Rotation utilities
// ============================================================

inline glm::dmat3 euler_to_matrix(const glm::dvec3& euler_deg)
{
    const double roll  = euler_deg.x * mouth_geometry::pi / 180.0;
    const double pitch = euler_deg.y * mouth_geometry::pi / 180.0;
    const double yaw   = euler_deg.z * mouth_geometry::pi / 180.0;

    const double cr = std::cos(roll),  sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw),   sy = std::sin(yaw);

    return glm::dmat3(
        cy*cp,              sy*cp,              -sp,
        cy*sp*sr - sy*cr,   sy*sp*sr + cy*cr,   cp*sr,
        cy*sp*cr + sy*sr,   sy*sp*cr - cy*sr,   cp*cr
    );
}

inline glm::dvec3 matrix_to_euler(const glm::dmat3& R)
{
    const double pitch = std::asin(-R[0][2]);
    const double roll  = std::atan2(R[1][2], R[2][2]);
    const double yaw   = std::atan2(R[0][1], R[0][0]);

    return glm::dvec3(
        roll  * 180.0 / mouth_geometry::pi,
        pitch * 180.0 / mouth_geometry::pi,
        yaw   * 180.0 / mouth_geometry::pi
    );
}

inline glm::dvec3 relative_orientation(const glm::dvec3& parent_deg,
                                        const glm::dvec3& child_deg)
{
    const glm::dmat3 R_parent = euler_to_matrix(parent_deg);
    const glm::dmat3 R_child  = euler_to_matrix(child_deg);
    const glm::dmat3 R_rel    = glm::transpose(R_parent) * R_child;
    return matrix_to_euler(R_rel);
}

// ============================================================
// IK forward declarations
// ============================================================

class RobotKinematics;
inline void neck_ik(RobotState& state,
                    const std::array<glm::vec3, 6>& base,
                    const std::array<glm::vec3, 6>& head);
inline void jaw_ik(RobotState& state);
inline void eye_ik(RobotState& state, const RobotKinematics& kin);
inline void mouth_ik(RobotState& state);

// ============================================================
// Kinematics class
// ============================================================

class RobotKinematics
{
public:
    RobotKinematics() = default;

    const RobotState& state() const { return state_; }
    RobotState&       state()       { return state_; }

    // eye calibration results
    double yaw_centre_left  = 0.0;
    double yaw_centre_right = 0.0;
    double pitch_lower      = 0.0;

    // runtime attachment points — corrected by RLS calibration
    std::array<glm::vec3, 6> base_ = NECK_BASE;
    std::array<glm::vec3, 6> head_ = NECK_HEAD;

private:
    RobotState state_{};
};

// ============================================================
// MARTWY KOD - wylaczony z kompilacji (#if 0), nieuzywany.
// tensioning_sequence i eye_calibration zastapione przez MotionControl
// (procedury Tension i Eyes). Wysylaly ramki ESP poza cyklem FTDI,
// bez protokolu bezpieczenstwa - nie podlaczac ponownie.
// ============================================================
#if 0

// ============================================================
// Tensioning sequence
// ============================================================

inline void tensioning_sequence(FtdiSpi& spi, SharedState& state)
{
    constexpr int CYCLES      = 3;
    constexpr int FRAME_MS    = 33;
    constexpr int HALF_FRAMES = 30;

    state.esp2_eye.tx.cmd_jog = 0xFF;

    for (int cycle = 0; cycle < CYCLES; ++cycle)
    {
        for (int i = 0; i < HALF_FRAMES; ++i)
        {
            for (int m = 0; m < 8; ++m)
                state.esp2_eye.tx.motor[m] = TENSION_K[m];
            spi.transferEsp(state.esp2_eye);
            std::this_thread::sleep_for(std::chrono::milliseconds(FRAME_MS));
        }

        for (int i = 0; i < HALF_FRAMES; ++i)
        {
            for (int m = 0; m < 8; ++m)
                state.esp2_eye.tx.motor[m] = -SLACK_K[m];
            spi.transferEsp(state.esp2_eye);
            std::this_thread::sleep_for(std::chrono::milliseconds(FRAME_MS));
        }
    }

    state.esp2_eye.tx.cmd_jog = 0x00;
    for (int m = 0; m < 8; ++m)
        state.esp2_eye.tx.motor[m] = 0.0f;
    spi.transferEsp(state.esp2_eye);
}

// ============================================================
// Eye calibration sequence
// ============================================================

inline void eye_calibration(FtdiSpi& spi, SharedState& state,
                             RobotKinematics& kin)
{
    auto send = [&](float m1, float m2, float m3, float m4)
    {
        state.esp2_eye.tx.motor[0] = m1;
        state.esp2_eye.tx.motor[1] = m2;
        state.esp2_eye.tx.motor[2] = m3;
        state.esp2_eye.tx.motor[3] = m4;
        state.esp2_eye.tx.cmd_jog  = 0x0F;
        spi.transferEsp(state.esp2_eye);
        std::this_thread::sleep_for(std::chrono::milliseconds(EYE_CALIBRATION_FRAME));
    };

    auto run_for_ms = [&](float m1, float m2, float m3, float m4, int ms)
    {
        const int frames = ms / EYE_CALIBRATION_FRAME;
        for (int i = 0; i < frames; ++i)
            send(m1, m2, m3, m4);
    };

    auto zero_motors = [&](uint8_t mask)
    {
        state.esp2_eye.tx.cmd_jog  = 0x00;
        state.esp2_eye.tx.cmd_zero = mask;
        for (int i = 0; i < 4; ++i)
            state.esp2_eye.tx.motor[i] = 0.0f;
        spi.transferEsp(state.esp2_eye);
        state.esp2_eye.tx.cmd_zero = 0x00;
        std::this_thread::sleep_for(std::chrono::milliseconds(EYE_CALIBRATION_FRAME));
    };

    // motors 0 & 1 — yaw
    run_for_ms(EYE_CALIBRATION_CURRENT, EYE_CALIBRATION_CURRENT, 0.0f, 0.0f,
               EYE_CALIBRATION_MS);
    run_for_ms(0.0f, 0.0f, 0.0f, 0.0f, EYE_CALIBRATION_PAUSE);
    zero_motors(0x03);

    run_for_ms(-EYE_CALIBRATION_CURRENT, -EYE_CALIBRATION_CURRENT, 0.0f, 0.0f,
               EYE_CALIBRATION_MS);

    spi.transferEsp(state.esp2_eye);
    kin.yaw_centre_left  = state.esp2_eye.rx.encoder[0] / 2.0;
    kin.yaw_centre_right = state.esp2_eye.rx.encoder[1] / 2.0;

    zero_motors(0x03);
    run_for_ms(EYE_CALIBRATION_CURRENT, EYE_CALIBRATION_CURRENT, 0.0f, 0.0f,
               EYE_CALIBRATION_MS / 2);
    zero_motors(0x03);

    // motors 2 & 3 — pitch
    run_for_ms(0.0f, 0.0f, -EYE_CALIBRATION_CURRENT, -EYE_CALIBRATION_CURRENT,
               EYE_CALIBRATION_MS);
    zero_motors(0x0C);
    kin.pitch_lower = 0.0;
    run_for_ms(0.0f, 0.0f, 0.0f, 0.0f, EYE_CALIBRATION_PAUSE);

    state.esp2_eye.tx.cmd_jog = 0x00;
    spi.transferEsp(state.esp2_eye);
}

#endif // MARTWY KOD: tensioning_sequence, eye_calibration

// ============================================================
// Mouth IK
// ============================================================

inline void mouth_ik(RobotState& state)
{
    constexpr double L1 = mouth_geometry::crank;
    constexpr double L2 = mouth_geometry::coupler;
    constexpr double D  = mouth_geometry::half_spacing;

    // Left lips: up/down is reversed on the robot.
    state.servo_lip_left_up    = -std::clamp(state.lip_left_up, -LIP_LIMIT, LIP_LIMIT);
    state.servo_lip_left_down  = -std::clamp(state.lip_left_down, -LIP_LIMIT, LIP_LIMIT);
    state.servo_lip_right_up   = std::clamp(state.lip_right_up, -LIP_LIMIT, LIP_LIMIT);
    state.servo_lip_right_down = std::clamp(state.lip_right_down, -LIP_LIMIT, LIP_LIMIT);

    state.mouth_reachable = true;

    auto solve_corner = [&](double cx, double cy,
                            double& angle_a, double& angle_b)
    {
        auto solve_arm = [&](double sy, double sign) -> double
        {
            const double dx       = cx;
            const double dy       = cy - sy;
            const double dc       = std::sqrt(dx*dx + dy*dy);

            if (!std::isfinite(dc) || dc == 0 || dc > L1 + L2 || dc < std::abs(L1 - L2))
            {
                state.mouth_reachable = false;
                return 0.0;
            }

            const double alpha    = std::atan2(dy, dx);
            const double cos_beta = (L1*L1 + dc*dc - L2*L2) / (2.0 * L1 * dc);
            const double beta     = std::acos(std::clamp(cos_beta, -1.0, 1.0));
            // GUI zero has the crank pointing towards the other servo.
            const double zero = sy < 0 ? mouth_geometry::pi/2 : -mouth_geometry::pi/2;
            for(double angle : {alpha + sign * beta, alpha - sign * beta}) {
                const double relative = std::remainder(angle-zero,2*mouth_geometry::pi);
                if(std::abs(relative)<=mouth_geometry::servo_limit+1e-9)
                    return relative*180.0/mouth_geometry::pi;
            }
            state.mouth_reachable=false;
            return 0;
        };

        angle_a = solve_arm(-D, +1.0);
        angle_b = solve_arm(+D, -1.0);
    };

    solve_corner(state.corner_left.x,   state.corner_left.y,
                 state.servo_corner_left_a,  state.servo_corner_left_b);
    // Right corner: up/down is reversed on the robot (geometry is symmetric in y).
    solve_corner(-state.corner_right.x, -state.corner_right.y,
                 state.servo_corner_right_a, state.servo_corner_right_b);
}

// ============================================================
// Jaw IK
// ============================================================

inline void jaw_ik(RobotState& state)
{
    constexpr double CRANK   = 12.0;
    constexpr double COUPLER = 55.0;
    constexpr double JAW_ARM = 30.0;
    constexpr double GROUND  = 48.0;

    const double pitch = std::clamp(state.jaw.pitch, -JAW_PITCH_LIMIT, JAW_PITCH_LIMIT);

    const double th4 = pitch * mouth_geometry::pi / 180.0;

    const double K1 = GROUND / CRANK;
    const double K2 = GROUND / JAW_ARM;
    const double K3 = (CRANK*CRANK - COUPLER*COUPLER + JAW_ARM*JAW_ARM + GROUND*GROUND)
                    / (2.0 * CRANK * JAW_ARM);

    const double A = std::cos(th4) - K1 - K2 * std::cos(th4) + K3;
    const double B = -2.0 * std::sin(th4);
    const double C = K1 - (K2 + 1.0) * std::cos(th4) + K3;

    const double disc = B*B - 4.0*A*C;
    if (disc < 0.0) { state.jaw_reachable = false; return; }

    const double th2      = 2.0 * std::atan((-B - std::sqrt(disc)) / (2.0 * A));
    // Previously sent the absolute linkage angle (about 67.431 deg at pitch=0).
    // Send deviation from neutral: ESP adds 90 deg to motor[6/7] itself.
    const double A0 = 1.0 - K1 - K2 + K3;
    const double C0 = K1 - (K2 + 1.0) + K3;
    const double th2Zero = 2.0 * std::atan(-std::sqrt(-4.0*A0*C0) / (2.0*A0));
    state.servo_jaw_pitch = (th2 - th2Zero) * 180.0 / mouth_geometry::pi;

    state.motor_jaw_left = state.jaw.slide_left;
    state.motor_jaw_right = state.jaw.slide_right;
    state.jaw_reachable    = true;
}

// ============================================================
// Eye IK
// ============================================================

inline void eye_ik(RobotState& state, const RobotKinematics& kin)
{
    constexpr double EYE_YAW_ARM      = 30.0;
    constexpr double PITCH_GEAR_RATIO = 166.0 / 12.0;

    const double left_yaw   = std::clamp(state.eye_left.yaw,  -(double)EYE_LIMIT, (double)EYE_LIMIT);
    const double right_yaw  = std::clamp(state.eye_right.yaw, -(double)EYE_LIMIT, (double)EYE_LIMIT);
    const double pitch      = std::clamp(state.eye_pitch,     -(double)EYE_LIMIT, (double)EYE_LIMIT);

    state.motor_eye_left_yaw  = kin.yaw_centre_left  + EYE_YAW_ARM * std::sin(left_yaw  * mouth_geometry::pi / 180.0);
    state.motor_eye_right_yaw = kin.yaw_centre_right + EYE_YAW_ARM * std::sin(right_yaw * mouth_geometry::pi / 180.0);
    state.motor_eye_pitch     = kin.pitch_lower + pitch / PITCH_GEAR_RATIO;
}

// ============================================================
// Neck IK
// ============================================================

inline void neck_ik(RobotState& state,
                    const std::array<glm::vec3, 6>& base,
                    const std::array<glm::vec3, 6>& head)
{
    const glm::dvec3 bottom = glm::clamp(state.neck_bottom,
                                          glm::dvec3(-NECK_JOINT_LIMIT),
                                          glm::dvec3( NECK_JOINT_LIMIT));
    const glm::dvec3 top    = glm::clamp(state.neck_top,
                                          glm::dvec3(-NECK_JOINT_LIMIT),
                                          glm::dvec3( NECK_JOINT_LIMIT));

    const glm::dmat3 R_bottom = euler_to_matrix(bottom);
    const glm::dmat3 R_top    = euler_to_matrix(top);

    const glm::dvec3 joint1 = glm::dvec3(NECK_JOINT1_POS);
    const glm::dvec3 joint2 = glm::dvec3(NECK_JOINT2_POS);

    for (int i = 0; i < 6; ++i)
    {
        const glm::dvec3 p = glm::dvec3(head[i]);

        const glm::dvec3 after_top    = joint2 + R_top    * (p         - joint2);
        const glm::dvec3 after_bottom = joint1 + R_bottom * (after_top - joint1);

        // Send the change from the neutral length (encoders read 0 at neutral after tensioning).
        const glm::dvec3 diff = after_bottom - glm::dvec3(base[i]);
        state.motor_neck[i]   = glm::length(diff) - glm::length(p - glm::dvec3(base[i]));
    }
}

// ============================================================
// MARTWY KOD - wylaczony z kompilacji (#if 0), nieuzywany.
// MotionPlanner zastapiony przez scheduler MotionControl (desired, advanceGroups).
// Wlasny watek wysylal ramki ESP poza cyklem FTDI, bez protokolu
// bezpieczenstwa - nie podlaczac ponownie.
// ============================================================
#if 0

// ============================================================
// Motion planner
// ============================================================

struct MotionPlanner
{
    std::mutex mutex;
    RobotState desired{};
    RobotState current{};
    bool       running = false;

    void setDesired(const RobotState& d)
    {
        std::lock_guard<std::mutex> lock(mutex);
        desired = d;
    }

    void run(FtdiSpi& spi, SharedState& hw_state, RobotKinematics& kin)
    {
        running = true;

        while (running)
        {
            RobotState local_desired;
            {
                std::lock_guard<std::mutex> lock(mutex);
                local_desired = desired;
            }

            // IK on desired and current to find motor positions
            RobotState ik_desired = local_desired;
            neck_ik(ik_desired, kin.base_, kin.head_);
            jaw_ik(ik_desired);
            eye_ik(ik_desired, kin);
            mouth_ik(ik_desired);

            RobotState ik_current = current;
            neck_ik(ik_current, kin.base_, kin.head_);
            jaw_ik(ik_current);
            eye_ik(ik_current, kin);
            mouth_ik(ik_current);

            // find largest motor delta
            double max_delta = 0.0;
            for (int i = 0; i < 6; ++i)
                max_delta = std::max(max_delta,
                    std::abs(ik_desired.motor_neck[i] - ik_current.motor_neck[i]));

            max_delta = std::max(max_delta, std::abs(ik_desired.motor_jaw_left    - ik_current.motor_jaw_left));
            max_delta = std::max(max_delta, std::abs(ik_desired.motor_jaw_right   - ik_current.motor_jaw_right));
            max_delta = std::max(max_delta, std::abs(ik_desired.motor_eye_left_yaw  - ik_current.motor_eye_left_yaw));
            max_delta = std::max(max_delta, std::abs(ik_desired.motor_eye_right_yaw - ik_current.motor_eye_right_yaw));
            max_delta = std::max(max_delta, std::abs(ik_desired.motor_eye_pitch     - ik_current.motor_eye_pitch));

            // interpolation factor
            const double time_to_reach = max_delta / MOTION_MAX_SPEED;
            const double steps         = std::max(1.0, time_to_reach * (1000.0 / MOTION_FRAME_MS));
            const double alpha         = 1.0 / steps;

            // interpolate inputs
            current.neck_bottom = glm::mix(current.neck_bottom, local_desired.neck_bottom, alpha);
            current.neck_top    = glm::mix(current.neck_top,    local_desired.neck_top,    alpha);

            current.eye_pitch       += alpha * (local_desired.eye_pitch       - current.eye_pitch);
            current.eye_left.yaw    += alpha * (local_desired.eye_left.yaw    - current.eye_left.yaw);
            current.eye_right.yaw   += alpha * (local_desired.eye_right.yaw   - current.eye_right.yaw);

            current.jaw.pitch += alpha * (local_desired.jaw.pitch - current.jaw.pitch);
            current.jaw.slide_left += alpha * (local_desired.jaw.slide_left - current.jaw.slide_left);
            current.jaw.slide_right += alpha * (local_desired.jaw.slide_right - current.jaw.slide_right);

            current.lip_left_up    += alpha * (local_desired.lip_left_up    - current.lip_left_up);
            current.lip_left_down  += alpha * (local_desired.lip_left_down  - current.lip_left_down);
            current.lip_right_up   += alpha * (local_desired.lip_right_up   - current.lip_right_up);
            current.lip_right_down += alpha * (local_desired.lip_right_down - current.lip_right_down);

            current.corner_left.x  += alpha * (local_desired.corner_left.x  - current.corner_left.x);
            current.corner_left.y  += alpha * (local_desired.corner_left.y  - current.corner_left.y);
            current.corner_right.x += alpha * (local_desired.corner_right.x - current.corner_right.x);
            current.corner_right.y += alpha * (local_desired.corner_right.y - current.corner_right.y);

            // IK on interpolated current
            RobotState ik_step = current;
            neck_ik(ik_step, kin.base_, kin.head_);
            jaw_ik(ik_step);
            eye_ik(ik_step, kin);
            mouth_ik(ik_step);

            // -------------------------------------------------------
            // Pack into SharedState
            // -------------------------------------------------------

            // ESP_EYE
            // EYE motors as labelled on the cables: 1 left horizontal, 2 left vertical, 3 right horizontal, 4 right vertical,
            // 5 right jaw slide, 6 left jaw slide.
            hw_state.esp2_eye.tx.motor[0] = static_cast<float>(ik_step.motor_eye_left_yaw);
            hw_state.esp2_eye.tx.motor[1] = static_cast<float>(ik_step.motor_eye_pitch);  // common
            hw_state.esp2_eye.tx.motor[2] = static_cast<float>(ik_step.motor_eye_right_yaw);
            hw_state.esp2_eye.tx.motor[3] = static_cast<float>(ik_step.motor_eye_pitch);  // common
            hw_state.esp2_eye.tx.motor[4] = static_cast<float>(ik_step.motor_jaw_right);
            hw_state.esp2_eye.tx.motor[5] = static_cast<float>(ik_step.motor_jaw_left);

            hw_state.esp2_eye.tx.servo[0] = static_cast<float>(ik_step.servo_lip_left_up);
            hw_state.esp2_eye.tx.servo[1] = static_cast<float>(ik_step.servo_lip_left_down);
            hw_state.esp2_eye.tx.servo[2] = static_cast<float>(ik_step.servo_corner_left_a);
            hw_state.esp2_eye.tx.servo[3] = static_cast<float>(ik_step.servo_corner_left_b);

            // ESP_NECK
            for (int i = 0; i < 6; ++i)
                hw_state.esp1_neck.tx.motor[i] = static_cast<float>(ik_step.motor_neck[i]);

            hw_state.esp1_neck.tx.motor[6] = static_cast<float>(ik_step.servo_jaw_pitch);
            hw_state.esp1_neck.tx.motor[7] = static_cast<float>(ik_step.servo_jaw_pitch);

            hw_state.esp1_neck.tx.servo[0] = static_cast<float>(ik_step.servo_lip_right_up);
            hw_state.esp1_neck.tx.servo[1] = static_cast<float>(ik_step.servo_lip_right_down);
            hw_state.esp1_neck.tx.servo[2] = static_cast<float>(ik_step.servo_corner_right_a);
            hw_state.esp1_neck.tx.servo[3] = static_cast<float>(ik_step.servo_corner_right_b);

            spi.transferEsp(hw_state.esp2_eye);
            spi.transferEsp(hw_state.esp1_neck);

            std::this_thread::sleep_for(std::chrono::milliseconds(MOTION_FRAME_MS));
        }
    }

    void stop() { running = false; }
};

#endif // MARTWY KOD: MotionPlanner
