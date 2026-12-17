#pragma once
#include "shared_state.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

// PC half of the safety protocol. Requires matching ESP firmware.
// TX bytes 5..7: requests, requests_check (requests XOR 0x7F), sequence.
// RX flags[0..2]: errors, errors^0x7f, ESP frame index; [3..4] CRC; [5] ZERO acknowledgment;
// [6..7] transient warnings, warnings^0x7f.
// A reply with a wrong CRC or status pair is rejected (transient, shown as a warning);
// only no valid reply for commTimeout is an error.
// Index: the ESP counts its own frames FF..00 once after boot, then 7F..00 repeating.
// The PC does not copy it: it counts along and sends the index it expects the ESP
// to send in the same exchange. A restarted ESP (FF) receiving a running index
// knows it was not reset deliberately; the PC sees an unexpected index.
// No floats or padding are repurposed.
namespace esp_safety {
constexpr uint8_t Probe=1, Reset=2, RelayOff=4, TlcOff=8;
constexpr auto handshakeTimeout=std::chrono::seconds(5);
// No exchange with an ESP for this long after its RESET: it boots and starts
// its SPI slave without CS activity. The handshake timeout counts afterwards.
constexpr auto resetPause=std::chrono::seconds(3);
constexpr auto commTimeout=std::chrono::milliseconds(500); // no valid reply while ready: error
constexpr auto warningHold=std::chrono::seconds(1);        // a rejected reply stays visible this long
inline uint8_t next(uint8_t n) {return n ? uint8_t(n-1) : uint8_t(0x7f);}
inline bool validPair(uint8_t a,uint8_t b) {return !(a&0x80) && !(b&0x80) && (a^b)==0x7f;}
inline std::string indexText(uint8_t expected,uint8_t received) {
    const char* hex="0123456789ABCDEF";
    return std::string(" (oczekiwany ")+hex[expected>>4]+hex[expected&15]+", odebrany "+hex[received>>4]+hex[received&15]+")";
}
inline void header(EspTx& tx,uint8_t request,uint8_t sequence) {
    tx.requests=request;tx.requests_check=request^0x7f;tx.sequence=sequence;
}
inline double limit(int a) {return a>=14?90:a>=8?200:(a==1 || a==3)?30:25;}
inline bool active(int a) {return a!=6 && a!=7;}
// Allowed jump between frames: factor x max_speed (config.csv) x dt.
// Jaw pitch (neck 6-7, axes 14-15) uses potentiometers whose ADC noise needs a wider margin.
inline std::string jumpText(double from,double to,double allowed) {
    char text[96];
    std::snprintf(text,sizeof(text),", skok %.3f (z %.3f na %.3f), dozwolony %.3f",std::abs(to-from),from,to,allowed);
    return text;
}
inline double jumpFactor(int a) {return a==14 || a==15 ? 100.0 : 3.0;}
// Jaw pitch potentiometer readings (deg, 90 = centre): allowed range instead of a jump check.
constexpr double potentiometerMin=10.0, potentiometerMax=170.0;
struct Link {
    using Clock=std::chrono::steady_clock;
    enum class Phase {Resetting,Synchronizing,Ready,Fault};
    Phase phase=Phase::Fault;
    uint8_t errors=0;
    // Index sent in the next exchange = index expected from the ESP in that exchange.
    // Until locked: FF, the first index of a freshly booted ESP.
    uint8_t sequence=0xff;
    bool locked=false, ignoreReply=false;
    Clock::time_point quietUntil{};
    // Diagnostics: index sent by the PC / received from the ESP in the first exchanges after lock.
    std::array<std::array<uint8_t,2>,10> indexLog{};
    int indexLogCount=0;
    void logIndex(uint8_t sent,uint8_t received) {
        if(locked && indexLogCount<int(indexLog.size())) indexLog[indexLogCount++]={{sent,received}};
    }
    bool quiet(Clock::time_point now=Clock::now()) const {return now<quietUntil;}
    std::string localError;
    bool responding=false;
    bool replySeen=false;
    std::array<uint8_t,8> rawStatus{};
    Clock::time_point started{},lastReply{},lastTx{};
    Clock::time_point lastValidReply{}, rejectedAt{};
    uint8_t espWarnings=0; // transient warnings reported by the ESP (flags[6])
    // esp_reset_reason() values reported by the ESP (bytes 40-41), from the last valid reply.
    uint8_t resetReason=0, unexpectedResetReason=0;
    bool resetReasonKnown=false;
    std::array<double,8> previousPosition{},previousCommand{};
    std::array<bool,8> positionValid{},commandValid{},zeroPending{};
    std::array<double,8> zeroTarget{};
    bool positionSuspect=false; // a position reading failed: do not restore positions after reset
    bool ready() const {return phase==Phase::Ready;}
    void begin(Clock::time_point now=Clock::now()) {*this=Link{};phase=Phase::Resetting;started=now;}
    void fail(const std::string& reason) {phase=Phase::Fault;if(localError.empty()) localError=reason;}
    void transportFailure() {
        // Unknown whether the ESP counted this exchange: index tracking is lost.
        responding=false;locked=false;sequence=0xff;ignoreReply=false;fail("Blad transmisji FTDI do ESP");
    }
    // Call once per completed exchange; returns the index that exchange carried.
    uint8_t advance() {const uint8_t sent=sequence;if(locked) sequence=next(sequence);return sent;}
    void control(EspTx& tx) {
        tx={};tx.cmd_jog=0xff;
        header(tx,phase==Phase::Resetting?Reset:phase==Phase::Synchronizing?uint8_t(0):uint8_t(Probe|RelayOff|TlcOff),sequence);
        // RESET is a one-shot request. Missing replies must never resend it.
        // Its own reply was prepared before the restart and is ignored;
        // further exchanges (no request) poll until the restarted ESP sends index FF.
        if(phase==Phase::Resetting) {phase=Phase::Synchronizing;ignoreReply=true;}
    }
    // Reply integrity: status pair and CRC. A rejected reply is transient: it is only
    // remembered as a warning; persistent rejection ends in a timeout.
    bool accept(const EspRx& rx,Clock::time_point now) {
        rawStatus=rx.flags;replySeen=true;
        if(!validPair(rx.flags[0],rx.flags[1]) || !espRxCrcValid(rx)) {rejectedAt=now;return false;}
        responding=true;lastValidReply=now;
        espWarnings=validPair(rx.flags[6],rx.flags[7])?rx.flags[6]:0;
        resetReason=rx.reset_reason;unexpectedResetReason=rx.unexpected_reset_reason;resetReasonKnown=true;
        return true;
    }
    bool rejectedRecently(Clock::time_point now=Clock::now()) const {
        return rejectedAt!=Clock::time_point{} && now-rejectedAt<warningHold;
    }
    // Ready board without a valid reply for commTimeout: communication error.
    bool timedOut(Clock::time_point now=Clock::now()) {
        if(!ready() || now-lastValidReply<=commTimeout) return false;
        responding=false;fail("Timeout komunikacji: brak poprawnej odpowiedzi ESP przez 500 ms");
        return true;
    }
    void controlReply(const EspRx& rx,Clock::time_point now=Clock::now()) {
        rawStatus=rx.flags;replySeen=true;
        if(ignoreReply) {
            // RESET was delivered: stay silent while the ESP reboots.
            ignoreReply=false;quietUntil=now+resetPause;started=quietUntil;return;
        }
        const uint8_t sent=advance();
        logIndex(sent,rx.flags[2]);
        // Rejected reply (also uninitialized ones during reboot): the handshake timeout
        // covers a persistent problem.
        if(!accept(rx,now)) {
            if(phase!=Phase::Fault && now-started>handshakeTimeout)
                fail("Timeout: brak poprawnej odpowiedzi ESP (CRC / para statusu)");
            return;
        }
        if(phase==Phase::Fault) {errors|=rx.flags[0];return;}
        if(now-started>handshakeTimeout) {fail("Timeout synchronizacji indeksu ESP");return;}
        // Indices 80..FF occur only in the first pass after boot, so any of them
        // marks a freshly booted ESP (its first FF frame may be lost). Below 80: keep waiting.
        if(!locked && !(rx.flags[2]&0x80)) return;
        if(locked && rx.flags[2]!=sent) {fail("Nieprawidlowy indeks ESP podczas synchronizacji"+indexText(sent,rx.flags[2]));return;}
        errors|=rx.flags[0];
        if(errors) {fail("ESP zglosil blad po resecie");return;}
        // The first-pass index locks the count (next exchange: both use the following
        // index); the next matching index confirms that both sides count together.
        if(locked) {phase=Phase::Ready;lastValidReply=now;}
        else {locked=true;sequence=next(rx.flags[2]);logIndex(sent,rx.flags[2]);}
    }
    bool validateCommand(const EspTx& tx,int base,const std::array<double,16>& speed,Clock::time_point now=Clock::now()) {
        for(float v:tx.servo) if(!std::isfinite(v)) {fail("NaN / Inf w poleceniu serwa");return false;}
        for(float v:tx.led) if(!std::isfinite(v)) {fail("NaN / Inf w poleceniu LED");return false;}
        for(int n=0;n<8;++n) {
            const double v=tx.motor[n];const int a=base+n;
            if(!std::isfinite(v)) {fail("NaN / Inf: motor "+std::to_string(n));return false;}
            if(!active(a)) continue;
            const bool jog=tx.cmd_jog&(1u<<n),zero=tx.cmd_zero&(1u<<n);
            const double pwm=v+(a>=14?90:0);
            if((jog && std::abs(pwm)>4095) || (!jog && std::abs(v)>limit(a))) {
                fail("Polecenie poza zakresem: motor "+std::to_string(n));return false;
            }
            if(!jog && !zero && commandValid[n]) {
                const double dt=std::chrono::duration<double>(now-lastTx).count();
                const double allowed=jumpFactor(a)*speed[a]*dt;
                if(std::abs(v-previousCommand[n])>allowed+1e-5) {
                    fail("Nadmierny skok polecenia: motor "+std::to_string(n)+jumpText(previousCommand[n],v,allowed));return false;
                }
            }
        }
        return true;
    }
    // What the PC sent in this exchange, independent of the reply.
    void noteSent(const EspTx& tx,Clock::time_point now) {
        for(int n=0;n<8;++n) {
            if(tx.cmd_zero&(1u<<n)) {zeroPending[n]=true;zeroTarget[n]=tx.motor[n];}
            commandValid[n]=!(tx.cmd_jog&(1u<<n)) && !(tx.cmd_zero&(1u<<n)) && !zeroPending[n];
            previousCommand[n]=tx.motor[n];
        }
        lastTx=now;
    }
    enum class Reply {Ok, Rejected, Failed};
    Reply reply(const EspRx& rx,const EspTx& tx,int base,const std::array<double,16>& speed,Clock::time_point now=Clock::now()) {
        const uint8_t sent=advance();
        logIndex(sent,rx.flags[2]);
        // Rejected reply: readings unknown this cycle; the timeout covers persistence.
        if(!accept(rx,now)) {noteSent(tx,now);return Reply::Rejected;}
        errors|=rx.flags[0];
        if(errors) {fail("ESP zglosil blad");return Reply::Failed;}
        if(rx.flags[2]!=sent) {
            fail(std::string(rx.flags[2]&0x80 ? "Nieoczekiwany restart ESP (indeks >= 0x80)" : "Nieprawidlowy indeks ESP")+indexText(sent,rx.flags[2]));
            return Reply::Failed;
        }
        const double dt=std::chrono::duration<double>(now-lastReply).count();
        auto positions=previousPosition;
        for(int n=0;n<8;++n) {
            const int a=base+n;if(!active(a)) continue;
            const double v=n<6?rx.encoder[n]:rx.analog[n-6]-90.0;
            if(n>=6) {
                // Jaw pitch potentiometers: absolute, noisy; no jump check. A reading outside
                // 10..170 deg means a serious fault or a wiper that lost contact.
                const double angle=rx.analog[n-6];
                if(!std::isfinite(angle) || angle<potentiometerMin || angle>potentiometerMax) {
                    fail("Potencjometr poza zakresem 10-170 deg: motor "+std::to_string(n));return Reply::Failed;
                }
                positions[n]=v;
                continue;
            }
            if(!std::isfinite(v) || std::abs(v)>limit(a)) {
                positionSuspect=true;char detail[80];
                std::snprintf(detail,sizeof(detail),", odczyt %.3f, dozwolony zakres +/-%.3f",v,limit(a));
                fail("Nieprawidlowy odczyt pozycji: motor "+std::to_string(n)+detail+
                     ((a==1 || a==3)?" - zeslizgniecie z zebatki":""));return Reply::Failed;
            }
            const double allowed=jumpFactor(a)*speed[a]*dt;
            if(positionValid[n] && !zeroPending[n] && !(tx.cmd_zero&(1u<<n)) &&
               std::abs(v-previousPosition[n])>allowed+1e-5) {
                positionSuspect=true;fail("Nadmierny skok odczytu: motor "+std::to_string(n)+jumpText(previousPosition[n],v,allowed));return Reply::Failed;
            }
            positions[n]=v;
        }
        for(int n=0;n<8;++n) {
            // ZERO sets the reading to the value sent with it; the jump check resumes once
            // the ESP acknowledged it (flags[5]) and the reading shows that value.
            if(!(tx.cmd_zero&(1u<<n)) && zeroPending[n] && (rx.flags[5]&(1u<<n))
               && std::abs(positions[n]-zeroTarget[n])<0.05) zeroPending[n]=false;
            positionValid[n]=true;
        }
        noteSent(tx,now);
        previousPosition=positions;lastReply=now;
        return Reply::Ok;
    }
};
}
