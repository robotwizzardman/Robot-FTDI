#include "spi_init.h"
#include <cassert>
#include <limits>
#include <iostream>

static SpiRxFrame frame(uint8_t request, uint8_t index)
{
    SpiRxFrame value = {};
    value.requests = request;
    value.requests_check = request ^ 0x7F;
    value.sequence = index;
    return value;
}

static void synchronize(SafetyState& safety)
{
    safety_init(safety);
    safety.zero_frame_written = true;
    for (int axis = 0; axis < BOARD_ACTIVE_MOTOR_COUNT; ++axis)
    {
        float value = 0;
        if (axis >= APP_ENCODER_COUNT)
        {
            value = ANALOG_ANGLE_OFFSET[axis - APP_ENCODER_COUNT];
        }
        assert(safety_validate_feedback(safety, axis, value, 1000));
    }
    SpiRxFrame sync = frame(SAFETY_REQUEST_SYNC, 0xFF);
    assert(!safety_accept_frame(safety, sync, 1000));
    assert(safety.synchronized && safety.errors == 0);
    assert(!safety_outputs_allowed(safety));
}

int main()
{
    SafetyState safety;
    safety_init(safety);
    SpiTxFrame reply = {};
    safety_fill_status(safety, reply);
    assert(reply.flags_out[0] == 2);
    assert((reply.flags_out[0] ^ reply.flags_out[1]) == 0x7F);
    assert(!safety_outputs_allowed(safety));

    synchronize(safety);
    uint8_t index = 0xFE;
    for (unsigned i = 0; i < 1000; ++i)
    {
        SpiRxFrame normal = frame(0, index);
        assert(safety_accept_frame(safety, normal, 34000ULL + i * 33000ULL));
        assert(safety_outputs_allowed(safety));
        if (index == 0)
        {
            index = 0x7F;
        }
        else
        {
            --index;
        }
    }
    SpiRxFrame wrong_index = frame(0, 0xFF);
    assert(!safety_accept_frame(safety, wrong_index, 40000000));
    assert(safety.errors & SAFETY_ERROR_COMMUNICATION);
    assert(!safety_outputs_allowed(safety));
    assert(!safety_accept_frame(safety, frame(SAFETY_REQUEST_SYNC, 0xFF), 40001000));
    assert(!safety.synchronized); // SYNC cannot clear a real latched fault.

    for (unsigned bit = 0; bit < 8; ++bit)
    {
        synchronize(safety);
        SpiRxFrame bad = frame(0, 0xFE);
        bad.requests_check ^= 1 << bit;
        assert(!safety_accept_frame(safety, bad, 34000));
        assert(safety.errors & SAFETY_ERROR_FRAME);
    }
    synchronize(safety);
    SpiRxFrame bad = frame(0, 0xFE);
    bad.motor_cmd[0] = std::numeric_limits<float>::quiet_NaN();
    assert(!safety_accept_frame(safety, bad, 34000));
    assert(safety.errors & SAFETY_ERROR_NOT_FINITE);
    synchronize(safety);
    bad = frame(0, 0xFE);
    bad.motor_cmd[0] = SAFETY_POSITION_LIMIT[0] + 1;
    assert(!safety_accept_frame(safety, bad, 34000));
    assert(safety.errors & SAFETY_ERROR_COMMAND);
    synchronize(safety);
    assert(safety_accept_frame(safety, frame(0, 0xFE), 34000));
    bad = frame(0, 0xFD);
    bad.motor_cmd[0] = 2;
    assert(!safety_accept_frame(safety, bad, 67000));
    assert(safety.errors & SAFETY_ERROR_COMMAND);

    synchronize(safety);
    SpiRxFrame jog = frame(0, 0xFE);
    jog.cmd_jog = 0xFF;
    for (int axis = 0; axis < MOTOR_COUNT; ++axis)
    {
        jog.motor_cmd[axis] = 4095;
        if (axis >= APP_ENCODER_COUNT)
        {
            jog.motor_cmd[axis] -= ANALOG_ANGLE_OFFSET[axis - APP_ENCODER_COUNT];
        }
    }
    assert(safety_accept_frame(safety, jog, 34000));
    SpiRxFrame position = frame(0, 0xFD);
    assert(safety_accept_frame(safety, position, 67000)); // PWM is not compared with mm.

    synchronize(safety);
    safety.previous_position_valid[0] = false;
    assert(safety_validate_feedback(safety, 0, 10, 20000));
    assert(safety_validate_feedback(safety, 0, 10.5f, 40000));
    safety_rebase_axis(safety, 0, 0, 40000);
    assert(safety_validate_feedback(safety, 0, 0, 60000));
    assert(!safety_validate_feedback(safety, 0, 2, 80000));
    assert(safety.errors & SAFETY_ERROR_POSITION);
    synchronize(safety);
    assert(!safety_validate_feedback(safety, 0, 1000000, 20000));
    assert(safety.errors & SAFETY_ERROR_POSITION);

    synchronize(safety);
    assert(safety_accept_frame(safety, frame(0, 0xFE), 34000));
    assert(safety.relay_requested);
    safety_latch_error(safety, SAFETY_ERROR_POSITION);
    safety_on_tlc_cycle(safety, true, true);
    assert(safety.relay_requested);
    safety_on_tlc_cycle(safety, true, false);
    assert(!safety.relay_requested); // Failed TLC write must not prevent relay cutoff.
    assert(safety.errors & SAFETY_ERROR_HARDWARE);
    assert(safety.errors & SAFETY_ERROR_POSITION);

    synchronize(safety);
    safety_check_timeout(safety, 500000);
    assert(!safety.fault_latched);
    safety_check_timeout(safety, 502000);
    assert(safety.fault_latched);
    SpiRxFrame reset = frame(SAFETY_REQUEST_RESET, 0xFF);
    assert(!safety_accept_frame(safety, reset, 503000));
    assert(safety.reset_pending);
    safety_on_tlc_cycle(safety, true, true);
    safety_on_tlc_cycle(safety, true, true);
    safety.relay_off_confirmed = true;
    assert(!safety_restart_ready(safety));
    safety.reset_ack_sent = true;
    assert(safety_restart_ready(safety));
    // Repeated RESET must not restart the two-cycle countdown.
    assert(!safety_accept_frame(safety, reset, 504000));
    assert(safety_restart_ready(safety));

    synchronize(safety);
    assert(safety_accept_frame(safety, frame(0, 0xFE), 34000));
    SpiRxFrame stop = frame(SAFETY_REQUEST_PROBE | SAFETY_REQUEST_RELAY_OFF | SAFETY_REQUEST_TLC_OFF, 17);
    stop.motor_cmd[0] = 1000000;
    assert(!safety_accept_frame(safety, stop, 67000));
    assert(!safety.relay_requested && !safety_outputs_allowed(safety));
    assert(!safety.fault_latched); // Explicit STOP is not a new hardware fault.
    assert(!safety_accept_frame(safety, frame(SAFETY_REQUEST_SYNC, 0xFF), 100000));
    assert(safety.synchronized);

    synchronize(safety);
    SpiRxFrame zero = frame(0, 0xFE);
    zero.cmd_zero = zero.cmd_jog = 1;
    assert(safety_accept_frame(safety, zero, 34000));
    assert(safety.pending_zero_mask == 1);
    assert(safety_accept_frame(safety, frame(0, 0xFD), 67000));
    assert(safety.pending_zero_mask == 1); // New frame cannot erase an unconsumed ZERO.
    std::cout << "Firmware safety tests passed: " << BOARD_NAME << "\n";
}
