// PC half of the ESP protocol (esp_safety.hpp) against a simulated ESP reply.
// Build: g++ -std=c++17 -Iinclude tests/esp_protocol_test.cpp -o build/esp_protocol_test.exe
// Simulated replies only: this does not prove the hardware or the firmware.
#include "esp_safety.hpp"
#include <cstdlib>
#include <iostream>

#define CHECK(condition) do {if(!(condition)) {std::cerr<<"FAILED line "<<__LINE__<<": "<<#condition<<'\n';std::exit(1);}} while(false)

using namespace esp_safety;
using Clock=Link::Clock;
using namespace std::chrono_literals;

// Reply as the ESP builds it (spi_fill_tx_from_shared): status pair, index,
// ZERO acknowledgment, warning pair, CRC over bytes 0-2, 5-7, 8-39.
static EspRx espReply(uint8_t errors,uint8_t index,uint8_t warnings=0,uint8_t zeroDone=0,float encoder0=0) {
    EspRx rx{};
    rx.flags[0]=errors;rx.flags[1]=errors^0x7f;rx.flags[2]=index;
    rx.flags[5]=zeroDone;rx.flags[6]=warnings;rx.flags[7]=warnings^0x7f;
    rx.encoder[0]=encoder0;rx.analog={90,90};
    std::uint16_t crc=crc16Update(0xFFFF,rx.data(),3);
    crc=crc16Update(crc,rx.data()+5,3);
    crc=crc16Update(crc,rx.data()+offsetof(EspRx,encoder),offsetof(EspRx,padding)-offsetof(EspRx,encoder));
    rx.flags[3]=uint8_t(crc);rx.flags[4]=uint8_t(crc>>8);
    return rx;
}

// RESET, pause, lock on a first-pass index, ready on the next matching index.
static Link synchronizedLink(Clock::time_point& t,uint8_t& espIndex) {
    Link link;link.begin(t);
    EspTx tx{};link.control(tx);
    CHECK(tx.requests==Reset && tx.requests_check==(Reset^0x7f) && tx.sequence==0xff);
    link.controlReply(espReply(0,0x42),t);           // reply prepared before the restart: ignored
    CHECK(link.quiet(t) && link.phase==Link::Phase::Synchronizing);
    t+=resetPause+1ms;
    CHECK(!link.quiet(t));
    link.control(tx);CHECK(tx.requests==Sync && tx.sequence==0xff);
    link.controlReply(EspRx{},t);                    // ESP still starting: zeros, rejected, no fault
    CHECK(link.phase==Link::Phase::Synchronizing && !link.locked);
    espIndex=0xfd;                                   // first FF frames may be lost
    link.control(tx);link.controlReply(espReply(0,espIndex),t);
    CHECK(link.locked && link.sequence==next(espIndex));
    espIndex=next(espIndex);
    link.control(tx);CHECK(tx.sequence==espIndex);
    link.controlReply(espReply(0,espIndex),t);
    CHECK(link.ready());
    espIndex=next(espIndex);
    return link;
}

int main() {
    // Index: FF..00 once, then 7F..00 repeating.
    {
        uint8_t n=0xff;for(int i=0;i<255;++i) n=next(n);
        CHECK(n==0 && next(n)==0x7f);
        CHECK(validPair(0,0x7f) && !validPair(0,0) && !validPair(0xff,0xff));
    }
    // CRC of PC frames covers only the fields the PC sets.
    {
        EspTx tx{};tx.motor[3]=1.5f;header(tx,0,0x33);
        const auto crc=espTxCrc(tx);
        tx.led[3]=123.0f;tx.dma_dummy=0xAA;
        CHECK(espTxCrc(tx)==crc);
        tx.motor[3]=1.6f;CHECK(espTxCrc(tx)!=crc);
    }
    // CRC of ESP replies: any flipped covered bit is detected.
    {
        auto rx=espReply(0,0x10,0,0x03);CHECK(espRxCrcValid(rx));
        for(int byte: {0,1,2,5,6,7,8,20,39}) {
            auto bad=rx;bad.data()[byte]^=0x04;CHECK(!espRxCrcValid(bad));
        }
        auto padding=rx;padding.padding[10]=0x55;CHECK(espRxCrcValid(padding));
    }
    std::array<double,16> speed{};speed.fill(10);
    // Normal exchanges, a rejected reply (transient), recovery.
    {
        auto t=Clock::now();uint8_t esp=0;
        Link link=synchronizedLink(t,esp);
        EspTx tx{};header(tx,0,link.sequence);t+=33ms;
        CHECK(link.reply(espReply(0,esp),tx,0,speed,t)==Link::Reply::Ok);
        esp=next(esp);t+=33ms;header(tx,0,link.sequence);
        auto bad=espReply(0,esp);bad.flags[3]^=1;    // wrong CRC
        CHECK(link.reply(bad,tx,0,speed,t)==Link::Reply::Rejected);
        CHECK(link.ready() && link.localError.empty() && link.rejectedRecently(t));
        esp=next(esp);t+=33ms;header(tx,0,link.sequence);
        CHECK(link.reply(espReply(0,esp,0x01),tx,0,speed,t)==Link::Reply::Ok); // ESP: rejected a PC frame
        CHECK(link.espWarnings==1);
        CHECK(!link.rejectedRecently(t+warningHold+1ms));
    }
    // Only rejected replies for longer than commTimeout: communication error.
    {
        auto t=Clock::now();uint8_t esp=0;
        Link link=synchronizedLink(t,esp);
        EspTx tx{};
        for(int i=0;i<10;++i) {
            t+=33ms;header(tx,0,link.sequence);
            CHECK(link.reply(EspRx{},tx,0,speed,t)==Link::Reply::Rejected);
            CHECK(!link.timedOut(t));
        }
        t+=commTimeout;
        CHECK(link.timedOut(t) && link.phase==Link::Phase::Fault && !link.localError.empty());
    }
    // Index mismatch (e.g. unexpected ESP restart) is a latched error.
    {
        auto t=Clock::now();uint8_t esp=0;
        Link link=synchronizedLink(t,esp);
        EspTx tx{};header(tx,0,link.sequence);t+=33ms;
        CHECK(link.reply(espReply(0,0xff),tx,0,speed,t)==Link::Reply::Failed);
        CHECK(link.phase==Link::Phase::Fault);
    }
    // An error reported by the ESP is a latched error.
    {
        auto t=Clock::now();uint8_t esp=0;
        Link link=synchronizedLink(t,esp);
        EspTx tx{};header(tx,0,link.sequence);t+=33ms;
        CHECK(link.reply(espReply(0x08,esp),tx,0,speed,t)==Link::Reply::Failed);
        CHECK(link.errors==0x08);
    }
    // ZERO with a value: the jump check waits for the acknowledgment and the new reading.
    {
        auto t=Clock::now();uint8_t esp=0;
        Link link=synchronizedLink(t,esp);
        EspTx tx{};header(tx,0,link.sequence);t+=33ms;
        CHECK(link.reply(espReply(0,esp),tx,0,speed,t)==Link::Reply::Ok);   // reading 0
        esp=next(esp);t+=33ms;
        tx={};tx.cmd_zero=1;tx.cmd_jog=1;tx.motor[0]=12.0f;header(tx,0,link.sequence);
        CHECK(link.reply(espReply(0,esp),tx,0,speed,t)==Link::Reply::Ok);   // stale reading
        CHECK(link.zeroPending[0]);
        esp=next(esp);t+=33ms;
        tx={};tx.cmd_jog=1;header(tx,0,link.sequence);
        CHECK(link.reply(espReply(0,esp,0,0x01,12.0f),tx,0,speed,t)==Link::Reply::Ok); // 0 -> 12: no jump error
        CHECK(!link.zeroPending[0]);
    }
    std::cout<<"esp_protocol_test OK\n";
}
