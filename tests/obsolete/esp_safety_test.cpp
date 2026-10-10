#include "esp_safety.hpp"
#include <cassert>
#include <iostream>
using namespace esp_safety;
EspRx response(uint8_t errors,uint8_t seq,uint8_t request) {
    EspRx r{};r.flags[0]=errors;r.flags[1]=errors^0x7f;r.flags[2]=seq;r.flags[3]=request;
    r.analog={90,90};return r;
}
Link ready(Link::Clock::time_point t) {
    Link l;l.begin(t);EspTx tx{};l.control(tx);assert(tx.requests==Reset);
    l.controlReply(response(2,0xff,Reset),t);
    assert(l.phase==Link::Phase::Synchronizing);
    l.controlReply(response(0,0xff,Sync),t);assert(l.ready());return l;
}
int main() {
    for(int a=0;a<128;++a) {assert(validPair(a,a^0x7f));assert(!validPair(a,(a^0x7f)|0x80));}
    assert(!validPair(0,0));assert(!validPair(255,255));
    uint8_t n=255;for(int i=0;i<255;++i)n=next(n);assert(n==0);assert(next(n)==127);
    n=127;for(int i=0;i<127;++i)n=next(n);assert(n==0);assert(next(n)==127);
    auto t=Link::Clock::now();std::array<double,16> speed{};speed.fill(10);
    Link l;l.begin(t);EspTx request{};l.control(request);assert(request.requests==Reset);
    for(int i=0;i<100;++i) {
        l.controlReply(EspRx{},t);l.control(request);
        assert(request.requests==Sync && l.phase==Link::Phase::Synchronizing);
    }
    l.controlReply(EspRx{},t+std::chrono::seconds(6));assert(l.phase==Link::Phase::Fault);
    l=ready(t);EspTx tx{};
    assert(l.validateCommand(tx,0,speed,t));assert(l.reply(response(0,255,Sync),tx,0,speed,t));
    assert(l.sequence==253 && l.expected==254);
    auto later=t+std::chrono::milliseconds(33);
    tx.motor[0]=0.5;assert(l.validateCommand(tx,0,speed,later));
    tx.motor[0]=2;assert(!l.validateCommand(tx,0,speed,later));
    l=ready(t);tx={};tx.motor[2]=31;assert(!l.validateCommand(tx,0,speed,t));
    l=ready(t);tx={};tx.motor[0]=std::numeric_limits<float>::quiet_NaN();assert(!l.validateCommand(tx,0,speed,t));
    l=ready(t);tx={};assert(!l.reply(response(0,254,Sync),tx,0,speed,t));
    l=ready(t);assert(!l.reply(response(8,255,Sync),tx,0,speed,t));assert(l.errors==8);
    l=ready(t);auto r=response(0,255,Sync);r.encoder[0]=1000000;assert(!l.reply(r,tx,0,speed,t));
    l=ready(t);assert(l.reply(response(0,255,Sync),tx,8,speed,t));
    r=response(0,254,0);r.encoder[0]=2;assert(!l.reply(r,tx,8,speed,later));
    l=ready(t);tx={};r=response(0,255,Sync);r.encoder[0]=10;
    assert(l.reply(r,tx,0,speed,t));
    tx.cmd_zero=tx.cmd_jog=1;r=response(0,254,0);r.encoder[0]=10;
    assert(l.reply(r,tx,0,speed,later));tx.cmd_zero=0;r=response(0,253,0);
    assert(l.reply(r,tx,0,speed,later+std::chrono::milliseconds(33)));
    assert(!l.zeroPending[0]);
    l=ready(t);tx={};tx.cmd_jog=0xc0;tx.motor[6]=tx.motor[7]=-90;
    assert(l.validateCommand(tx,8,speed,t));
    // A valid reply after a latched fault does not release motion.
    l.fail("test");l.controlReply(response(0,255,Sync),t);assert(!l.ready());
    std::cout<<"ESP safety tests passed (no hardware)\n";
}
