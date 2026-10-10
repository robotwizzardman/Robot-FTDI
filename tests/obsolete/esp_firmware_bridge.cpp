#include "spi_init.h"
#include <cstring>

static SafetyState firmware;
static SpiTxFrame queued;
static uint64_t reboot_until;
static unsigned restart_count;
static uint64_t last_tlc;

extern "C" void firmware_boot()
{
    safety_init(firmware);
    firmware.zero_frame_written = true;
    firmware.relay_off_confirmed = true;
    for (int axis = 0; axis < BOARD_ACTIVE_MOTOR_COUNT; ++axis)
    {
        float value = 0;
        if (axis >= APP_ENCODER_COUNT)
        {
            value = ANALOG_ANGLE_OFFSET[axis - APP_ENCODER_COUNT];
        }
        safety_validate_feedback(firmware, axis, value, 0);
    }
    queued = SpiTxFrame();
    queued.analog_angle[0] = queued.analog_angle[1] = 90;
    safety_fill_status(firmware, queued);
    reboot_until = 0;
    last_tlc = 0;
}

extern "C" unsigned firmware_restarts()
{
    return restart_count;
}

extern "C" void firmware_exchange(const void* outgoing, void* incoming, uint64_t now)
{
    if (reboot_until != 0)
    {
        if (now < reboot_until)
        {
            std::memset(incoming, 0, sizeof(SpiTxFrame));
            return;
        }
        firmware_boot();
    }
    // Exactly the queued response, not the status of the incoming frame.
    std::memcpy(incoming, &queued, sizeof(queued));
    if (firmware.reset_pending && queued.flags_out[3] == SAFETY_REQUEST_RESET)
    {
        firmware.reset_ack_sent = true;
    }
    SpiRxFrame received;
    std::memcpy(&received, outgoing, sizeof(received));
    safety_accept_frame(firmware, received, now);
    safety_check_timeout(firmware, now);
    if (now - last_tlc >= 40000)
    {
        safety_on_tlc_cycle(firmware, !safety_outputs_allowed(firmware), true);
        last_tlc = now;
    }
    firmware.relay_off_confirmed = !firmware.relay_requested;
    safety_fill_status(firmware, queued);
    if (safety_restart_ready(firmware))
    {
        ++restart_count;
        reboot_until = now + 1200000;
    }
}
