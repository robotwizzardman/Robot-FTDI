#pragma once
#include "kinematyka.h"
#include <fstream>
#include <sstream>
#include <string>
#include <climits>
#include "esp_safety.hpp"
#include "esp_debug_writer.hpp"
#include <cstdio>
#include <functional>
#include <mutex>
#include <vector>
#include <optional>

// config.csv is written by the motion worker and by the GUI (camera_* rows): one lock for both.
inline std::mutex& configFileMutex() {static std::mutex m; return m;}
// Rows of config.csv owned by the GUI; MotionControl::save() keeps them unchanged.
inline bool guiConfigRow(const std::string& line) {return line.rfind("camera_",0)==0;}

// GUI input spans; MotionControl scales them to the travel measured by homing before sending.
constexpr double EYE_INPUT_LIMIT=25.0;       // eye yaw / pitch: +/- this = full measured travel
constexpr double JAW_SLIDE_INPUT_LIMIT=14.0; // jaw slide: 0..this = full measured travel
// Owned by the FTDI worker; caller serializes GUI access with its mutex.
class MotionControl {
public:
    using Clock = std::chrono::steady_clock;
    enum class Mode { Idle, Move, Jog, Eyes, Jaw, Tension, EyesManual };
    struct View {
        std::array<double,16> position{};
        std::array<std::uint64_t,16> zeroRevision{}; // GUI consumes per-axis zero events.
        std::array<double,16> maxSpeed = [] {std::array<double,16> v{};v.fill(10.0);return v;}();
        // Jog PWM per axis (magnitude, 0..4095); each jogged axis uses its own value.
        std::array<int,16> jogPwm = [] {std::array<int,16> v{};for(int a=0;a<16;++a) v[a]=a<8?612:(a<14?800:300);return v;}();
        std::array<double,16> offset{}; // Session-only adjustment, in logical axis units.
        std::array<float,16> sent{}; // Last successfully transferred motor[] values, in wire coordinates.
        std::array<bool,16> sentValid{}, sentJog{};
        std::array<bool,16> inverted{};
        std::array<double,2> jawRange{};
        std::array<double,2> eyeRange{}; // horizontal travel measured by eye homing {left, right}
        std::array<double,2> eyeVRange{}; // vertical travel {left, right}: manual homing measured, automatic 2 x back-off
        // Distance kept from each end of the scaled travel: {eye horizontal, eye vertical, jaw slide}.
        std::array<double,3> rangeMargin{{0.5,0.5,0.5}};
        std::array<int,2> tensionPwm{{-800,550}};
        std::array<double,2> tensionPhaseSeconds{{0.99,0.99}}; int tensionCycles=3;
        // Eyes: forward/reverse/up PWM, horizontal/up times, travel back from the upper limit, pause, return timeout.
        // Jaw: forward/reverse PWM, travel time, pause.
        std::array<double,12> homing{{750,-750,-750,4,4,30,1,4,612,-612,4,1}};
        bool connected=false, moving=false, procedure=false, jogging=false;
        bool manualEyes=false; int stage=0; // manual eye homing running, current procedure stage
        std::string message;
    };
    View view;
    Mode mode=Mode::Idle;
    RobotKinematics kin;
    bool initialized=false; // at least one board initialized
    std::array<bool,2> boardInit{}; // eye, neck: command[] initialized from that board's readings
    std::array<esp_safety::Link,2> espLinks{}; // eye, neck; worker-owned
    // Without index: both boards (FTDI Online). With index: only that board;
    // the other one keeps running normally with IK and the scheduler.
    void beginEsp(int index=-1) {
        if(index<0) {
            mode=Mode::Idle;disconnected();view.moving=false;
            for(int m=0;m<2;++m) {planRestore(m);espLinks[m].begin();debugNote(m,"RESET (FTDI Online)");}
            return;
        }
        planRestore(index);
        espLinks[index].begin();
        debugNote(index,"RESET (klikniecie)");
        releaseBoard(index,"Przerwano: reset ESP");
    }
    // Diagnostics: one record per ESP exchange, only while the FTDI worker sets the sink.
    std::function<void(EspDebugWriter::Record&)> debugSink;
    std::array<std::string,2> debugEvent{}, debugError{};
    std::array<int,2> debugPhase{{-1,-1}};
    std::array<bool,2> debugLocked{}, debugQuiet{};
    void debugNote(int m,const std::string& text) {
        if(!debugSink) return;
        if(!debugEvent[m].empty()) debugEvent[m]+="; ";
        debugEvent[m]+=text;
    }
    void logExchange(int m,const EspModule& module,bool transferred) {
        if(!debugSink) return;
        const auto& link=espLinks[m];
        EspDebugWriter::Record r;
        r.board=m;r.phase=int(link.phase);r.transferred=transferred;r.status=module.exchange.status;
        r.txRequests=module.tx.requests;r.txSequence=module.tx.sequence;r.txZero=module.tx.cmd_zero;r.txJog=module.tx.cmd_jog;
        for(int n=0;n<8;++n) r.txMotor[n]=module.tx.motor[n];
        if(transferred) {
            r.rxFlags=module.rx.flags;
            r.pairOk=esp_safety::validPair(module.rx.flags[0],module.rx.flags[1]);r.crcOk=espRxCrcValid(module.rx);
            for(int n=0;n<6;++n) r.rxPosition[n]=module.rx.encoder[n];
            for(int n=0;n<2;++n) r.rxPosition[6+n]=module.rx.analog[n];
        }
        const char* phases[]={"Resetting","Synchronizing","Ready","Fault"};
        if(r.phase!=debugPhase[m]) {debugNote(m,std::string("faza -> ")+phases[r.phase]);debugPhase[m]=r.phase;}
        if(link.localError!=debugError[m]) {
            if(!link.localError.empty()) debugNote(m,"blad: "+link.localError);
            debugError[m]=link.localError;
        }
        if(link.locked!=debugLocked[m]) {if(link.locked) debugNote(m,"indeks zatrzasniety");debugLocked[m]=link.locked;}
        const bool quietNow=link.quiet();
        if(quietNow!=debugQuiet[m]) {if(quietNow) debugNote(m,"pauza po RESET");debugQuiet[m]=quietNow;}
        std::snprintf(r.event.data(),r.event.size(),"%s",debugEvent[m].c_str());
        debugEvent[m].clear();
        debugSink(r);
    }
    // Encoder positions are lost when an ESP restarts. Motors are self-braking and the relay
    // is off meanwhile, so the last readings are restored with ZERO after synchronization,
    // after any error: a stop by the PC keeps the readings at that moment, an error reported
    // by the ESP or a rejected reading keeps the last accepted readings before it.
    std::array<float,16> lastRaw{};       // last encoder readings, ESP units
    std::array<bool,2> lastRawValid{}, restoreOnInit{};
    void planRestore(int m) {restoreOnInit[m]=lastRawValid[m];}
    // Procedures, jog and ZERO that involve a board which is not ready are aborted.
    bool usesBoard(int m) const {
        if(mode==Mode::Jog) return ((jogAxes>>(m*8)) & 0xff)!=0;
        if(mode==Mode::Eyes || mode==Mode::Jaw || mode==Mode::EyesManual) return m==0;
        if(mode==Mode::Tension) return m==1;
        return false;
    }
    void releaseBoard(int m,const char* message) {
        boardInit[m]=false;initialized=boardInit[0] || boardInit[1];
        for(int a=m*8;a<m*8+8;++a) {zeroPending[a]=false;target[a]=command[a];} // no move left for this board
        if(usesBoard(m)) {
            mode=Mode::Idle;view.procedure=false;view.jogging=false;view.message=message;
        }
    }
    void blockEsp() {
        mode=Mode::Idle;disconnected();view.moving=false;
        view.message="Sterowanie zablokowane: blad ESP / oczekiwanie na synchronizacje";
    }
    // Frame for a board that is not ready: motors stopped (JOG, PWM 0),
    // servos keep their scheduled positions.
    void holdFrame(EspTx& tx,int m) const {
        tx.cmd_zero=0;tx.cmd_jog=0xff;
        for(int n=0;n<8;++n) {
            tx.motor[n]=float(wireCommand(m*8+n,0,true));
            tx.servo[n]=servos[m*8+n];
        }
    }
    // Error of one board: only that board stops (outputs zero, relay off) until it is reset.
    // The other board keeps running. Nothing is sent here: one exchange per board per cycle,
    // RELAY_OFF goes with the board's control frame in the next cycle.
    void stopBoard(int m,const std::string& reason) {
        espLinks[m].fail(reason); // keeps the first reason
        // Positions (last accepted readings) are saved at once and restored after the reset.
        positionsForce=true;
        debugNote(m,"stop plytki: "+reason+" -> RELAY_OFF w nastepnym cyklu");
        releaseBoard(m,"Przerwano: blad ESP");
    }
    // Offline / exit: no further cycle, so the stop frame is sent now
    // (the previous exchange was one cycle earlier).
    void sendStop(FtdiSpi& spi,SharedState& hw,int m) {
        auto& link=espLinks[m];
        if(link.quiet()) return; // rebooting after RESET: no CS activity
        EspModule& module=m==0?hw.esp2_eye:hw.esp1_neck;
        module.tx={};holdFrame(module.tx,m);
        esp_safety::header(module.tx,esp_safety::Probe|esp_safety::RelayOff|esp_safety::TlcOff,link.sequence);
        const bool ok=spi.transferEsp(module)==FtdiSpi::Error::Ok;
        if(!ok) link.transportFailure();
        else link.controlReply(module.rx);
        logExchange(m,module,ok);
    }
    // Contactors are in series: if one ESP cannot switch its relay off (hardware error),
    // the other one switches its relay off too.
    void relayInterlock() {
        constexpr std::uint8_t hardwareError=0x20;
        for(int m=0;m<2;++m) {
            auto& peer=espLinks[1-m];
            if((espLinks[m].errors & hardwareError) && peer.phase!=esp_safety::Link::Phase::Fault)
                stopBoard(1-m,"Wylaczono przekaznik: drugie ESP nie moze wylaczyc swojego");
        }
    }
    std::array<double,16> target{}, command{}, origin{};
    std::array<float,16> servos{};
    std::array<bool,16> used{};
    std::array<bool,16> zeroPending{};
    std::array<float,16> zeroWire{};      // value sent with the pending ZERO, ESP units
    std::array<double,16> zeroCommand{};  // the same value in command coordinates
    Clock::time_point zeroSentAt{};
    uint16_t jogAxes=0; // bit a = axis a jogged (several axes jog together)
    int jogDirection=0, stage=0;
    Clock::time_point lastJog{}, stageStart{};
    std::optional<Clock::time_point> jogReleased; // jog released, PWM 0 settle in progress
    // Manual eye homing: the user jogs to each end and confirms with "next".
    bool manualNextRequest=false;
    uint16_t manualAxes=0; int manualDirection=0; Clock::time_point manualJogAt{};
    std::array<double,2> top{}, bottom{}, verticalMid{};
    std::array<double,2> first{}, second{}, midpoint{}, pitchTarget{};
    // EYE motors as labelled on the cables: 1 left horizontal, 2 left vertical, 3 right horizontal, 4 right vertical,
    // 5 right jaw slide, 6 left jaw slide. Index = label - 1; pairs are {left, right}.
    static constexpr int EYE_H[2]={0,2}, EYE_V[2]={1,3}, JAW[2]={5,4};
    int pairAxis(int n) const {return mode==Mode::Eyes?EYE_H[n]:JAW[n];}

    MotionControl() {
        std::ifstream f("config.csv"); std::string line;
        const bool missing=!f;
        while(std::getline(f,line)) {
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line); std::string kind; int axis; double value;
            if(!(row>>kind>>axis>>value)) continue;
            if(kind=="homing" && axis>=0 && axis<12 && validHoming(axis,value)) view.homing[axis]=value;
            if(kind=="tension_pwm" && axis>=0 && axis<2 && std::isfinite(value) && std::abs(value)<=4095) view.tensionPwm[axis]=int(value);
            if(kind=="tension_time" && axis>=0 && axis<2 && std::isfinite(value) && value>0) view.tensionPhaseSeconds[axis]=value;
            if(kind=="tension_cycles" && std::isfinite(value) && value>=1 && value<=(INT_MAX-2)/2) view.tensionCycles=int(value);
            if(kind=="max_speed" && axis>=0 && axis<16 && std::isfinite(value) && value>0) view.maxSpeed[axis]=value;
            if(kind=="jog_pwm" && axis>=0 && axis<16 && std::isfinite(value) && value>=0 && value<=4095) view.jogPwm[axis]=int(value);
            if(kind=="invert" && axis>=0 && axis<16) view.inverted[axis]=value!=0;
            if(kind=="jaw_range" && axis>=0 && axis<2 && std::isfinite(value) && value>0) view.jawRange[axis]=value;
            if(kind=="eye_range" && axis>=0 && axis<2 && std::isfinite(value) && value>0) view.eyeRange[axis]=value;
            if(kind=="eye_v_range" && axis>=0 && axis<2 && std::isfinite(value) && value>0) view.eyeVRange[axis]=value;
            if(kind=="range_margin" && axis>=0 && axis<3 && std::isfinite(value) && value>=0) view.rangeMargin[axis]=value;
            if(kind=="offset" && axis>=0 && axis<16 && std::isfinite(value)) view.offset[axis]=value;
        }
        (void)missing; save(); // Also persist defaults for older configurations.
        loadPositions();
    }
    // Last encoder readings survive an application restart (positions.csv), so the first
    // synchronization after start restores them like after an ESP reset. Saved after a
    // change at most once per second, at once on Offline / exit / board error. A file
    // without its end marker (interrupted write) is ignored: homing is needed then.
    // Risk accepted by the operator: an axis moved by hand between sessions.
    static constexpr const char* positionsFile="positions.csv";
    bool positionsDirty=false, positionsForce=false;
    Clock::time_point positionsSavedAt{};
    void loadPositions() {
        std::ifstream f(positionsFile); std::string line;
        std::array<float,16> raw{}; std::array<bool,2> valid{}; bool complete=false;
        while(std::getline(f,line)) {
            std::replace(line.begin(),line.end(),',',' ');
            std::istringstream row(line); std::string kind; int index; double value;
            if(!(row>>kind>>index>>value)) continue;
            if(kind=="raw" && index>=0 && index<16 && std::isfinite(value)) raw[index]=float(value);
            if(kind=="valid" && index>=0 && index<2) valid[index]=value!=0;
            if(kind=="end") complete=true;
        }
        if(!complete) return;
        lastRaw=raw;lastRawValid=valid;
        // The scheduler starts from the stored positions, not from 0.
        for(int m=0;m<2;++m) if(valid[m])
            for(int a=m*8;a<m*8+6;++a) if(esp_safety::active(a))
                command[a]=target[a]=origin[a]=view.position[a]=positionTransform(a,raw[a]);
        if(valid[0] || valid[1]) view.message="Wczytano pozycje z positions.csv (przywrocenie po synchronizacji)";
    }
    void savePositions() {
        std::ofstream f(positionsFile); f<<"kind,index,value\n";
        for(int a=0;a<16;++a) f<<"raw,"<<a<<','<<lastRaw[a]<<'\n';
        for(int m=0;m<2;++m) f<<"valid,"<<m<<','<<lastRawValid[m]<<'\n';
        f<<"end,0,1\n";
        f.flush(); if(!f) view.message="Blad zapisu positions.csv";
        positionsDirty=positionsForce=false;positionsSavedAt=Clock::now();
    }
    void maybeSavePositions(Clock::time_point now) {
        if(positionsForce || (positionsDirty && now-positionsSavedAt>=std::chrono::seconds(1))) savePositions();
    }
    static bool validHoming(int i,double v) {
        if(i<0 || i>=12 || !std::isfinite(v)) return false;
        return (i<3 || i==8 || i==9)?std::abs(v)<=4095:v>0;
    }
    void setHoming(int i,double v) {if(!busy() && validHoming(i,v)) {view.homing[i]=v;save();}}
    bool busy() const {return mode!=Mode::Idle;}
    void setTensionPhaseSeconds(int phase,double value) {
        if(!busy() && phase>=0 && phase<2 && std::isfinite(value) && value>0) {view.tensionPhaseSeconds[phase]=value;save();}
    }
    void setTensionCycles(int value) { if(!busy() && value>0 && value<=(INT_MAX-2)/2) {view.tensionCycles=value;save();} }
    void setTensionPwm(int phase, int value) {
        if(busy() || phase<0 || phase>=2) return;
        view.tensionPwm[phase]=std::clamp(value,-4095,4095);save();
    }
    double sign(int a) const {return view.inverted[a]?-1.0:1.0;}
    static double reflectedPosition(int a, double value) {
        // Jaw pitch: ESP neck motor[6/7], centered on 90 deg, not zero.
        return (a==14 || a==15)?180.0-value:-value;
    }
    double positionTransform(int a, double value) const {
        return view.inverted[a]?reflectedPosition(a,value):value;
    }
    static double espOffset(int a) {return a==14 || a==15?90.0:0.0;}
    // Scheduler coordinates include the operator offset already.
    double measuredCommand(int a) const {return view.position[a]-espOffset(a);}
    double wireCommand(int a, double value, bool jog) const {
        // Current ESP tasks.cpp adds ANALOG_ANGLE_OFFSET even in jog mode.
        // Remove that addition for PWM only; position commands already are deviations.
        return value*sign(a)-(jog?espOffset(a):0.0);
    }
    void save() {
        std::lock_guard<std::mutex> lock(configFileMutex());
        std::vector<std::string> guiRows;
        {
            std::ifstream in("config.csv"); std::string line;
            while(std::getline(in,line)) if(guiConfigRow(line)) guiRows.push_back(line);
        }
        std::ofstream f("config.csv"); f<<"kind,axis,value\n";
        for(const auto& row:guiRows) f<<row<<'\n';
        for(int a=0;a<16;++a) f<<"invert,"<<a<<','<<view.inverted[a]<<'\n';
        for(int a=0;a<16;++a) f<<"max_speed,"<<a<<','<<view.maxSpeed[a]<<'\n';
        for(int a=0;a<16;++a) f<<"jog_pwm,"<<a<<','<<view.jogPwm[a]<<'\n';
        for(int a=0;a<2;++a) f<<"jaw_range,"<<a<<','<<view.jawRange[a]<<'\n';
        for(int a=0;a<2;++a) f<<"eye_range,"<<a<<','<<view.eyeRange[a]<<'\n';
        for(int a=0;a<2;++a) f<<"eye_v_range,"<<a<<','<<view.eyeVRange[a]<<'\n';
        for(int a=0;a<3;++a) f<<"range_margin,"<<a<<','<<view.rangeMargin[a]<<'\n';
        for(int i=0;i<12;++i) f<<"homing,"<<i<<','<<view.homing[i]<<'\n';
        for(int i=0;i<2;++i) {f<<"tension_pwm,"<<i<<','<<view.tensionPwm[i]<<'\n';f<<"tension_time,"<<i<<','<<view.tensionPhaseSeconds[i]<<'\n';}
        f<<"tension_cycles,0,"<<view.tensionCycles<<'\n';
        for(int a=0;a<16;++a) f<<"offset,"<<a<<','<<view.offset[a]<<'\n';
        f.flush(); if(!f) view.message="Blad zapisu config.csv";
    }
    void setJogPwm(int a, int value) {
        if(busy() || a<0 || a>=16 || value<0 || value>4095) return;
        view.jogPwm[a]=value;save();
    }
    void setMaxSpeed(int a, double value) {
        if(busy() || a<0 || a>=16 || !std::isfinite(value) || value<=0) return;
        view.maxSpeed[a]=value;save();
    }
    bool advanceGroups(std::array<double,16>& values) const {
        // Fixed budget per tick: delays never accumulate into a catch-up step.
        constexpr int groups[][2]={{0,4},{4,6},{8,14},{14,16}};
        bool done=true;
        for(const auto& group:groups) {
            double seconds=0;
            for(int a=group[0];a<group[1];++a) if(used[a])
                seconds=std::max(seconds,std::abs(target[a]-command[a])/view.maxSpeed[a]);
            const double alpha=seconds>0?std::min(1.0,(MOTION_FRAME_MS/1000.0)/seconds):1.0;
            for(int a=group[0];a<group[1];++a) if(used[a])
                values[a]=alpha==1?target[a]:command[a]+alpha*(target[a]-command[a]);
            done &= alpha==1;
        }
        return done;
    }
    void adjustOffset(int a, double delta) {
        if(busy() || a<0 || a>=16 || !std::isfinite(delta) || delta==0) return;
        // Steps are 0.1 / 1 / 10: keep the offset on the 0.1 grid (no float drift in config.csv).
        const double next=std::round((view.offset[a]+delta)*10.0)/10.0;
        const double change=next-view.offset[a];
        // Operator trim applies to every axis independently of homing travel limits.
        view.offset[a]=next;
        save(); // the offset is kept in config.csv
        if(initialized && view.connected && esp_safety::active(a)) {
            target=command;
            target[a]+=change;
            used.fill(false);
            used[a]=true;
            mode=Mode::Move;
            view.moving=true;
        }
    }
    void invert(int a) {
        if(busy() || a<0 || a>=16) return;
        view.inverted[a]=!view.inverted[a];
        view.position[a]=reflectedPosition(a,view.position[a]);
        view.offset[a]=-view.offset[a];
        command[a]=-command[a];
        target[a]=-target[a];
        origin[a]=-origin[a];
        if(a==JAW[0] || a==JAW[1]) view.jawRange[a==JAW[0]?0:1]=0;
        save();
    }
    void jog(uint16_t axes, bool forward, bool backward) {
        if(mode!=Mode::Idle && mode!=Mode::Jog) return;
        jogAxes=axes; jogDirection=(forward==backward)?0:(forward?1:-1);
        lastJog=Clock::now();
        if(view.connected && axes && jogDirection) mode=Mode::Jog;
    }
    void start(Mode m) {
        if(busy() || !view.connected) return;
        mode=m; stage=0; stageStart=Clock::now();
        view.procedure=true; view.message="Kalibracja w toku";
    }
    void startManualEyes() {
        if(busy() || !view.connected) return;
        start(Mode::EyesManual); manualNextRequest=false; manualDirection=0; manualAxes=0;
        view.message="Homing reczny oczu";
    }
    // Axes outside the current step are ignored (stages 0 / 7: horizontal, 1 / 2: vertical).
    void manualJog(uint16_t axes,int direction) {
        if(mode!=Mode::EyesManual) return;
        manualAxes=axes; manualDirection=direction; if(direction) manualJogAt=Clock::now();
    }
    void manualNext() {if(mode==Mode::EyesManual) manualNextRequest=true;}
    void cancelManual() {
        if(mode!=Mode::EyesManual) return;
        mode=Mode::Idle; view.procedure=false; view.message="Homing reczny przerwany";
    }
    bool desired(RobotState pose) {
        if(mode!=Mode::Idle && mode!=Mode::Move) return false;
        if(!initialized) {view.message="Najpierw polacz ESP"; return false;}
        // Inputs are scaled to the travel measured by homing, minus the margin at each end.
        // Eye horizontal: +/-EYE_INPUT_LIMIT -> +/-(eye_range/2 - margin) around the homing centre.
        std::array<double,2> eyeH{}, jaw{};
        for(int n=0;n<2;++n) {
            const double yaw=n==0?pose.eye_left.yaw:pose.eye_right.yaw;
            const double half=view.eyeRange[n]/2-view.rangeMargin[0];
            if(yaw!=0 && half<=0) {view.message="Brak zakresu poziomu oczu; wykonaj homing oczu"; return false;}
            eyeH[n]=std::clamp(yaw/EYE_INPUT_LIMIT,-1.0,1.0)*std::max(0.0,half);
        }
        // Eye vertical: +/-EYE_INPUT_LIMIT -> +/-(eye_v_range/2 - margin) around its zero
        // (manual homing: measured; automatic: back-off; none yet: back-off).
        std::array<double,2> eyeV{};
        for(int n=0;n<2;++n) {
            const double span=view.eyeVRange[n]>0?view.eyeVRange[n]:2*std::abs(view.homing[5]);
            const double half=span/2-view.rangeMargin[1];
            if(pose.eye_pitch!=0 && half<=0) {view.message="Zakres pionu oczu nie wiekszy niz margines"; return false;}
            eyeV[n]=std::clamp(pose.eye_pitch/EYE_INPUT_LIMIT,-1.0,1.0)*std::max(0.0,half);
        }
        // Jaw slide: 0..JAW_SLIDE_INPUT_LIMIT -> margin..(jaw_range - margin).
        for(int n=0;n<2;++n) {
            const double slide=n==0?pose.jaw.slide_left:pose.jaw.slide_right;
            if(!(slide>=0 && slide<=JAW_SLIDE_INPUT_LIMIT)) {view.message="Slide poza zakresem"; return false;}
            const double span=view.jawRange[n]-2*view.rangeMargin[2];
            if(span<=0) {
                if(slide!=0) {view.message="Brak zakresu szczeki; wykonaj homing szczeki"; return false;}
                continue;
            }
            jaw[n]=view.rangeMargin[2]+slide/JAW_SLIDE_INPUT_LIMIT*span;
            if(jaw[n]+view.offset[JAW[n]]<0 || jaw[n]+view.offset[JAW[n]]>view.jawRange[n]) {
                view.message="Slide z offsetem poza zakresem szczeki"; return false;
            }
        }
        neck_ik(pose,kin.base_,kin.head_); jaw_ik(pose); eye_ik(pose,kin); mouth_ik(pose);
        if(!pose.jaw_reachable || !pose.mouth_reachable) {view.message="Pozycja poza zakresem IK";return false;}
        auto next=command;
        next[EYE_H[0]]=eyeH[0]; next[EYE_H[1]]=eyeH[1];
        next[EYE_V[0]]=eyeV[0]; next[EYE_V[1]]=eyeV[1];
        next[JAW[0]]=jaw[0]; next[JAW[1]]=jaw[1];
        for(int n=0;n<6;++n) next[8+n]=pose.motor_neck[n];
        next[14]=next[15]=pose.servo_jaw_pitch;
        // Offset changes the destination, never the already scheduled output.
        for(int a=0;a<16;++a) if(esp_safety::active(a)) next[a]+=view.offset[a];
        for(double v:next) if(!std::isfinite(v)) {view.message="Niepoprawny wynik IK";return false;}
        // A board that is not initialized keeps its position (moves start after its first reply).
        for(int a=0;a<16;++a) if(!boardInit[a/8]) next[a]=command[a];
        target=next; used.fill(true); used[6]=used[7]=false;
        servos[0]=float(pose.servo_lip_left_up); servos[1]=float(pose.servo_lip_left_down);
        servos[2]=float(pose.servo_corner_left_a); servos[3]=float(pose.servo_corner_left_b);
        servos[8]=float(pose.servo_lip_right_up); servos[9]=float(pose.servo_lip_right_down);
        servos[10]=float(pose.servo_corner_right_a); servos[11]=float(pose.servo_corner_right_b);
        mode=Mode::Move; view.moving=true; return true;
    }
    void disconnected() {
        zeroPending.fill(false);
        if(view.procedure || mode==Mode::Jog) {mode=Mode::Idle; view.message="Przerwano. Uruchom kalibracje ponownie.";}
        view.connected=false; view.procedure=false; view.jogging=false;
        boardInit={};initialized=false;
    }
    // Offline / exit: stop both boards before relinquishing the bus.
    void halt(FtdiSpi& spi, SharedState& hw) {
        if(initialized) for(int m=0;m<2;++m) if(espLinks[m].ready()) {stopBoard(m,"FTDI Offline");sendStop(spi,hw,m);}
        if(positionsDirty || positionsForce) savePositions();
        disconnected();
    }
    // One pair of transfers per tick; never sleeps, so IMU reads retain service.
    bool tick(FtdiSpi& spi, SharedState& hw) {
        const auto now=Clock::now();
        maybeSavePositions(now);
        bool configChanged=false; // calibration ZERO resets an offset: config.csv is saved once
        EspModule* modules[]={&hw.esp2_eye,&hw.esp1_neck};
        // Boards that are not ready (reset, synchronization, fault) get control frames only.
        std::array<bool,2> ready{}, replyOk{};
        for(int m=0;m<2;++m) {
            auto& link=espLinks[m];
            ready[m]=link.ready();
            if(ready[m] && link.timedOut(now)) ready[m]=false; // no valid reply for 500 ms: error, RELAY_OFF in this cycle
            if(ready[m]) continue;
            if(boardInit[m] || usesBoard(m)) releaseBoard(m,"Przerwano: ESP niegotowe");
            if(link.quiet(now)) continue; // rebooting after RESET: no CS activity
            auto& tx=modules[m]->tx;
            link.control(tx);holdFrame(tx,m);
            const bool ok=spi.transferEsp(*modules[m])==FtdiSpi::Error::Ok;
            if(!ok) link.transportFailure();
            else link.controlReply(modules[m]->rx);
            logExchange(m,*modules[m],ok);
        }
        relayInterlock();
        for(int m=0;m<2;++m) ready[m]=ready[m] && espLinks[m].ready(); // the interlock may have stopped a board
        if(!ready[0] && !ready[1]) {blockEsp();return true;} // IMU acquisition and fault reporting stay alive
        // First frame of a board after synchronization: JOG with zero PWM, read positions.
        const std::array<bool,2> init{{ready[0] && !boardInit[0], ready[1] && !boardInit[1]}};
        auto oldCommand=command;
        const auto pendingAtStart=zeroPending;
        const bool waitingZero=std::any_of(zeroPending.begin(),zeroPending.end(),[](bool v){return v;});
        bool procedureZero=false; // ZERO pending on a board used by the running procedure
        for(int a=0;a<16;++a) procedureZero |= zeroPending[a] && usesBoard(a/8);
        std::array<bool,16> jogMask{}, zeroMask{}, restoreMask{};
        std::array<double,16> values=command;
        bool finalMove=false, finish=false, nextStage=false;
        // Axes waiting for a ZERO acknowledgment are held below; other axes and boards
        // keep running. Only a calibration procedure waits for its own ZERO.
        if(mode==Mode::Move) {
            finalMove=advanceGroups(values);
        } else if(mode==Mode::Jog) {
            const bool held=jogDirection && now-lastJog<std::chrono::milliseconds(250);
            for(int a=0;a<16;++a) if(jogAxes & (1u<<a)) {jogMask[a]=true;values[a]=held?double(view.jogPwm[a])*jogDirection:0;}
            // After release keep sending PWM 0 for 300 ms so the axis coasts to a stop
            // before PI takes over (the command follows the reading meanwhile).
            if(held) jogReleased.reset();
            else if(!jogReleased) jogReleased=now;
            else if(now-*jogReleased>=std::chrono::milliseconds(300)) {finish=true;jogReleased.reset();}
        } else if(view.procedure && !procedureZero) {
            const double seconds=std::chrono::duration<double>(now-stageStart).count();
            if(mode==Mode::Tension) {
                const int phases=2*view.tensionCycles;
                for(int a=8;a<14;++a) {jogMask[a]=true;values[a]=stage<phases?view.tensionPwm[stage%2]:0;}
                if(stage<phases && seconds>=view.tensionPhaseSeconds[stage%2]) nextStage=true;
                if(stage==phases && seconds>=1) nextStage=true;
                if(stage==phases+1) {
                    for(int a=8;a<14;++a) zeroMask[a]=true;
                    nextStage=true;
                }
                if(stage==phases+2) finish=true; // Clear ZERO while holding zero PWM.
            } else if(mode==Mode::Jaw) {
                for(int i=0;i<2;++i) {
                    const int a=JAW[i];
                    if(stage==0 || stage==2) {jogMask[a]=true;values[a]=view.homing[stage==0?8:9];}
                    if(stage==1 || stage==3 || stage==5) {jogMask[a]=true;values[a]=0;}
                    if(stage==4) {values[a]=0; zeroMask[a]=true; jogMask[a]=true;}
                }
                if((stage==0 || stage==2) && seconds>=view.homing[10]) nextStage=true;
                if((stage==1 || stage==3) && seconds>=view.homing[11]) nextStage=true;
                if(stage==4) nextStage=true;
                if(stage==5) finish=true;
            } else if(mode==Mode::EyesManual) {
                // Manual eye homing; the user jogs and confirms each end with "next".
                // Pauses (homing[6], PWM 0) let the axes come to rest before each move and each ZERO.
                //  0 horizontal to the first end (each eye, each direction), 1 vertical to the upper end,
                //  2 vertical to the lower end, 3 pause, 4 vertical PI to the middle, 5 pause, 6 vertical ZERO,
                //  7 horizontal to the second end, 8 pause, 9 horizontal PI to the middle, 10 pause,
                //  11 horizontal ZERO, 12 finish.
                // Arrival tolerance: the firmware hysteresis of the axis (vertical 0.5 deg).
                const bool held=manualDirection && now-manualJogAt<std::chrono::milliseconds(250);
                const bool userNext=manualNextRequest; manualNextRequest=false;
                auto pwm=[&](int a) {return held && (manualAxes & (1u<<a))?double(view.jogPwm[a])*manualDirection:0.0;};
                for(int i=0;i<2;++i) {
                    const int h=EYE_H[i], v=EYE_V[i];
                    if(stage<=8 || stage==10) {jogMask[h]=true;values[h]=(stage==0 || stage==7)?pwm(h):0;}
                    if(stage==9) values[h]=midpoint[i];
                    if(stage==11) {values[h]=0;zeroMask[h]=true;jogMask[h]=true;}
                    if(stage<=3 || stage==5) {jogMask[v]=true;values[v]=(stage==1 || stage==2)?pwm(v):0;}
                    if(stage==4) values[v]=verticalMid[i];
                    if(stage==6) {values[v]=0;zeroMask[v]=true;jogMask[v]=true;}
                }
                if((stage==0 || stage==1 || stage==2 || stage==7) && userNext) nextStage=true;
                if((stage==3 || stage==5 || stage==8 || stage==10) && seconds>=view.homing[6]) nextStage=true;
                if(stage==4 || stage==9) {
                    bool at=true;
                    for(int i=0;i<2;++i) {
                        const int a=stage==4?EYE_V[i]:EYE_H[i];
                        at &= std::abs(measuredCommand(a)-values[a])<(stage==4?0.5:0.05);
                    }
                    if(at) nextStage=true;
                    else if(seconds>view.homing[7]) {
                        stopBoard(0,stage==4?"Homing reczny: brak dojazdu pionu do srodka":"Homing reczny: brak dojazdu poziomu do srodka");ready[0]=false;
                    }
                }
                if(stage==6 || stage==11) nextStage=true;
                if(stage==12) finish=true;
            } else {
                // Eyes. The horizontal axes go to the first end and stay there (away from the
                // centre, where the eyes may collide) while the vertical axes home; then they go
                // to the second end and only then to the centre.
                //  0 horizontal JOG to the first end, 1 pause (first end recorded),
                //  2 vertical JOG to the upper limit, 3 pause, 4 vertical back off by homing[5],
                //  5 vertical ZERO at once (the mechanism may be back-drivable),
                //  6 horizontal JOG to the second end, 7 pause (second end recorded),
                //  8 horizontal to the centre (vertical held at 0), 9 horizontal ZERO, 10 finish.
                for(int i=0;i<2;++i) {
                    const int a=EYE_H[i];
                    if(stage==0 || stage==6) {jogMask[a]=true;values[a]=view.homing[stage==0?0:1];}
                    if((stage>=1 && stage<=5) || stage==7) {jogMask[a]=true;values[a]=0;}
                    if(stage==8) values[a]=midpoint[i];
                    if(stage==9) {values[a]=0; zeroMask[a]=true; jogMask[a]=true;}
                }
                for(int n=0;n<2;++n) {
                    const int a=EYE_V[n];
                    if(stage==2 || stage==3) {jogMask[a]=true;values[a]=stage==2?view.homing[2]:0;}
                    if(stage==4) values[a]=pitchTarget[n];
                    if(stage==5) {values[a]=0; zeroMask[a]=true; jogMask[a]=true;}
                }
                if((stage==0 || stage==6) && seconds>=view.homing[3]) nextStage=true;
                if((stage==1 || stage==3 || stage==7) && seconds>=view.homing[6]) nextStage=true;
                if(stage==2 && seconds>=view.homing[4]) nextStage=true;
                if(stage==4 || stage==8) {
                    bool at=true;
                    for(int i=0;i<2;++i) {const int a=stage==4?EYE_V[i]:EYE_H[i];at &= std::abs(measuredCommand(a)-values[a])<0.05;}
                    if(at) nextStage=true;
                    else if(seconds>view.homing[7]) {
                        stopBoard(0,stage==4?"Homing: brak dojazdu pionu oczu":"Homing: brak dojazdu do srodka");ready[0]=false;
                    }
                }
                if(stage==5 || stage==9) nextStage=true;
                if(stage==10) finish=true;
            }
        }
        // A board that is not ready holds its last command; it does not follow the scheduler.
        for(int m=0;m<2;++m) if(!ready[m]) for(int a=m*8;a<m*8+8;++a) values[a]=command[a];
        // Pending ZERO: hold zero PWM until the ESP acknowledged it and the reading shows the value.
        for(int a=0;a<16;++a) if(zeroPending[a]) {jogMask[a]=true;values[a]=0;}
        // First frame of a board: zero PWM; encoder positions restored with ZERO when known.
        for(int m=0;m<2;++m) if(init[m]) {
            debugNote(m,restoreOnInit[m]?"start plytki: przywracanie pozycji (ZERO)":"start plytki: odczyt pozycji");
            for(int a=m*8;a<m*8+8;++a) {
                jogMask[a]=true;zeroMask[a]=false;values[a]=0;
                if(restoreOnInit[m] && a-m*8<6 && esp_safety::active(a)) {zeroMask[a]=restoreMask[a]=true;}
            }
        }
        // Value sent with ZERO: calibration zero 0, restore the last reading.
        for(int a=0;a<16;++a) if(zeroMask[a]) {
            zeroWire[a]=restoreMask[a]?lastRaw[a]:0.0f;
            zeroCommand[a]=positionTransform(a,zeroWire[a]);
        }
        for(int m=0;m<2;++m) {
            if(!ready[m]) continue;
            auto& tx=modules[m]->tx; tx={};
            for(int n=0;n<8;++n) {
                int a=m*8+n;
                if(n>=6) zeroMask[a]=false; // ZERO only for encoders; motors 6-7 use absolute potentiometers
                tx.motor[n]=zeroMask[a]?zeroWire[a]:float(wireCommand(a,values[a],jogMask[a]));
                tx.servo[n]=servos[a];
                if(jogMask[a]) tx.cmd_jog|=uint8_t(1u<<n);
                if(zeroMask[a]) tx.cmd_zero|=uint8_t(1u<<n);
            }
            if(!espLinks[m].validateCommand(tx,m*8,view.maxSpeed)) {
                stopBoard(m,"Niepoprawne polecenie");ready[m]=false;
            }
        }
        for(int m=0;m<2;++m) {
            if(!ready[m]) continue;
            auto& tx=modules[m]->tx;
            esp_safety::header(tx,0,espLinks[m].sequence);
            if(spi.transferEsp(*modules[m])!=FtdiSpi::Error::Ok) {
                espLinks[m].transportFailure();logExchange(m,*modules[m],false);
                releaseBoard(m,"Przerwano: blad ESP");ready[m]=false;continue;
            }
            const auto result=espLinks[m].reply(modules[m]->rx,tx,m*8,view.maxSpeed);
            if(result==esp_safety::Link::Reply::Failed) {
                logExchange(m,*modules[m],true);
                stopBoard(m,"Niepoprawna odpowiedz ESP");ready[m]=false;continue;
            }
            replyOk[m]=result==esp_safety::Link::Reply::Ok;
            // Apply only axes whose ZERO frame was successfully transferred.
            // Do this per ESP so a failure of the other transfer cannot undo the reset.
            for(int n=0;n<6;++n) {
                const int a=m*8+n;
                if(zeroMask[a]) {
                    zeroPending[a]=true;zeroSentAt=now;
                    if(!restoreMask[a]) { // calibration zero: new coordinate origin
                        view.offset[a]=0;configChanged=true;
                        command[a]=target[a]=origin[a]=values[a]=oldCommand[a]=0;
                        ++view.zeroRevision[a];
                    }
                }
            }
            for(int n=0;n<8;++n) {
                view.sent[m*8+n]=tx.motor[n];view.sentValid[m*8+n]=true;
                view.sentJog[m*8+n]=(tx.cmd_jog & (1u<<n))!=0;
            }
            // Rejected reply (CRC / status pair): the frame was sent, readings are unknown
            // this cycle. Transient; the communication timeout covers persistence.
            if(!replyOk[m]) {
                debugNote(m,"odrzucona odpowiedz ESP (CRC / para statusu)");
                logExchange(m,*modules[m],true);continue;
            }
            bool boardPending=false;
            for(int n=0;n<8;++n) {
                const int a=m*8+n;
                if(!esp_safety::active(a)) continue;
                const double v=n<6?modules[m]->rx.encoder[n]:modules[m]->rx.analog[n-6];
                if(!std::isfinite(v)) {disconnected();return false;}
                // ZERO confirmed: acknowledged by the ESP and the reading shows the sent value.
                if(pendingAtStart[a] && (modules[m]->rx.flags[5] & (1u<<n)) && std::abs(v-zeroWire[a])<0.05) {
                    zeroPending[a]=false;debugNote(m,"ZERO potwierdzone: motor "+std::to_string(n));
                }
                // Until then the response may still contain the reading from before ZERO.
                if(zeroMask[a] || zeroPending[a]) view.position[a]=positionTransform(a,zeroWire[a]);
                else view.position[a]=positionTransform(a,v);
                if(n<6 && !zeroMask[a] && !zeroPending[a] && lastRaw[a]!=float(v)) {lastRaw[a]=float(v);positionsDirty=true;}
                boardPending |= zeroMask[a] || zeroPending[a];
            }
            if(!boardPending && !lastRawValid[m]) {lastRawValid[m]=true;positionsDirty=true;}
            logExchange(m,*modules[m],true);
        }
        view.connected=true;
        if(configChanged) save();
        // Axes of a board that is not ready keep their command (values above).
        for(int a=0;a<16;++a)
            command[a]=(zeroMask[a] || pendingAtStart[a] || zeroPending[a])?zeroCommand[a]:(jogMask[a]?measuredCommand(a):values[a]);
        bool resumeMove=false;
        // A move that ended while axes waited for ZERO continues once they are confirmed.
        for(int a=0;a<16;++a)
            resumeMove |= pendingAtStart[a] && !zeroPending[a] && used[a] && std::abs(target[a]-command[a])>1e-6;
        for(int m=0;m<2;++m) if(init[m] && ready[m] && replyOk[m]) {
            // Start from the measured positions and stay there: connecting never starts a move.
            for(int a=m*8;a<m*8+8;++a) command[a]=origin[a]=target[a]=measuredCommand(a);
            boardInit[m]=true;initialized=true;
        }
        if(waitingZero) {
            if(std::any_of(zeroPending.begin(),zeroPending.end(),[](bool v){return v;})
               && now-zeroSentAt>std::chrono::seconds(4)) {
                std::array<bool,2> late{};
                for(int a=0;a<16;++a) if(zeroPending[a]) late[a/8]=true;
                for(int m=0;m<2;++m) if(late[m]) stopBoard(m,"Brak potwierdzenia ZERO");
                return true;
            }
            // The procedure's own ZERO confirmed: its next stage starts timing now.
            bool stillProcedureZero=false;
            for(int a=0;a<16;++a) stillProcedureZero |= zeroPending[a] && usesBoard(a/8);
            if(procedureZero && !stillProcedureZero) stageStart=now;
        }
        if(finalMove) mode=Mode::Idle;
        if(resumeMove && mode==Mode::Idle) mode=Mode::Move;
        if(nextStage && mode==Mode::EyesManual) {
            if(stage==0) for(int n=0;n<2;++n) first[n]=measuredCommand(EYE_H[n]);
            if(stage==1) for(int n=0;n<2;++n) top[n]=measuredCommand(EYE_V[n]);
            if(stage==2) {
                bool valid=true;
                for(int n=0;n<2;++n) {
                    bottom[n]=measuredCommand(EYE_V[n]);verticalMid[n]=(top[n]+bottom[n])/2;
                    valid &= std::abs(top[n]-bottom[n])>0.05;
                }
                if(!valid) {view.message="Homing reczny: gorna i dolna krawedz pionu takie same";nextStage=false;}
            }
            if(stage==7) {
                bool valid=true;
                for(int n=0;n<2;++n) {
                    second[n]=measuredCommand(EYE_H[n]);midpoint[n]=(first[n]+second[n])/2;
                    valid &= std::abs(first[n]-second[n])>0.05;
                }
                if(!valid) {view.message="Homing reczny: krawedzie poziomu takie same";nextStage=false;}
            }
            if(nextStage) {++stage;stageStart=now;nextStage=false;}
        }
        if(nextStage) {
            if(mode==Mode::Eyes && stage==3)
                // Back off from the upper limit, opposite to the homing JOG direction.
                for(int n=0;n<2;++n) pitchTarget[n]=measuredCommand(EYE_V[n])-(view.homing[2]<0?-1.0:1.0)*view.homing[5];
            if(stage==1 && mode!=Mode::Tension) for(int n=0;n<2;++n) first[n]=measuredCommand(pairAxis(n));
            if(stage==(mode==Mode::Eyes?7:3) && mode!=Mode::Tension) {
                bool valid=true;
                for(int n=0;n<2;++n) {
                    second[n]=measuredCommand(pairAxis(n));midpoint[n]=(first[n]+second[n])/2;
                    valid &= first[n]-second[n]>0.05;
                }
                if(!valid) {stopBoard(0,"Homing: niepoprawny zakres");return true;}
            }
            ++stage;stageStart=now;
        }
        if(finish) {
            if(mode==Mode::EyesManual) {
                for(int n=0;n<2;++n) {view.eyeRange[n]=std::abs(first[n]-second[n]);view.eyeVRange[n]=std::abs(top[n]-bottom[n]);}
                save();
            }
            if(mode==Mode::Jaw) {for(int n=0;n<2;++n) view.jawRange[n]=std::abs(first[n]-second[n]);save();}
            if(mode==Mode::Eyes) {for(int n=0;n<2;++n) view.eyeRange[n]=std::abs(first[n]-second[n]);save();
                kin.yaw_centre_left=kin.yaw_centre_right=0;kin.pitch_lower=0;
                // Automatic homing: vertical travel = +/- back-off around its zero.
                for(int n=0;n<2;++n) view.eyeVRange[n]=2*std::abs(view.homing[5]);
                save();}
            mode=Mode::Idle;view.message="Zakonczono";
        }
        view.moving=mode==Mode::Move;view.jogging=mode==Mode::Jog;
        view.procedure=mode==Mode::Eyes || mode==Mode::Jaw || mode==Mode::Tension || mode==Mode::EyesManual;
        view.manualEyes=mode==Mode::EyesManual; view.stage=stage;
        return true;
    }
};
