#include "esp_safety.hpp"
#include <cassert>
#include <iostream>
extern "C" void firmware_boot();
extern "C" unsigned firmware_restarts();
extern "C" void firmware_exchange(const void*, void*, uint64_t);

int main()
{
    firmware_boot();
    esp_safety::Link pc;
    uint64_t now = 0;
    const auto epoch = esp_safety::Link::Clock::time_point();
    pc.begin(epoch);
    EspTx tx{};
    EspRx rx{};
    int resetRequests=0;
    for (int i = 0; i < 100 && !pc.ready(); ++i)
    {
        now += 33000;
        pc.control(tx);
        if(tx.requests==esp_safety::Reset) ++resetRequests;
        firmware_exchange(&tx, &rx, now);
        // Lose every RESET acknowledgement: PC must still send RESET only once.
        if(rx.flags[3]==esp_safety::Reset) rx={};
        pc.controlReply(rx, epoch + std::chrono::microseconds(now));
        assert(pc.phase != esp_safety::Link::Phase::Fault);
    }
    assert(pc.ready());
    assert(resetRequests==1);
    assert(firmware_restarts() == 1);
    std::array<double,16> speed{};
    speed.fill(10);
#ifdef TEST_NECK
    const int base = 8;
#else
    const int base = 0;
#endif
    for (int i = 0; i < 1000; ++i)
    {
        now += 33000;
        tx = EspTx();
        esp_safety::header(tx, 0, pc.sequence);
        assert(pc.validateCommand(tx, base, speed, epoch + std::chrono::microseconds(now)));
        firmware_exchange(&tx, &rx, now);
        if(!pc.reply(rx, tx, base, speed, epoch + std::chrono::microseconds(now))) {
            std::cerr << pc.localError << " iteration=" << i << "\n";
            return 1;
        }
    }
    std::cout << "Actual PC/ESP safety roundtrip passed: reboot, queued replies, 1000 frames\n";
}
