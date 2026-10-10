#include "motion_control.hpp"
#include <cassert>
#include <iostream>
#undef assert
#define assert(condition) do {if(!(condition)) {std::cerr<<"FAILED line "<<__LINE__<<": "<<#condition<<'\n';std::exit(1);}} while(false)

static bool failTransfer=false;
static std::array<double,16> physical{}, coordinate{};
static SharedState* hardware=nullptr;
static int transfers=0;
FtdiSpi::~FtdiSpi() {}
FtdiSpi::Error FtdiSpi::transferEsp(EspModule& m) {
    if(failTransfer) return Error::TransferFailed;
    ++transfers;
    assert((m.tx.cmd_zero & 0xC0)==0); // Never zero analog axes.
    for(int i=0;i<6;++i) if(m.tx.cmd_zero&(1<<i)) {
        assert(m.tx.motor[i]==0); // Offset must never leak into ZERO payload.
        assert(m.tx.cmd_jog&(1<<i)); // Hold PWM=0 while encoder changes.
    }
    int offset=&m==&hardware->esp2_eye?0:8;
    for(int i=0;i<8;++i) {
        int a=offset+i;
        const float beforeZero=float(physical[a]+coordinate[a]);
        if(m.tx.cmd_zero&(1<<i)) coordinate[a]=m.tx.motor[i]-physical[a];
        else if(m.tx.cmd_jog&(1<<i)) {
            const double duty=m.tx.motor[i]+(a>=14?90:0);
            if(duty!=0) physical[a]=std::clamp(physical[a]+duty*0.01,-7.0,7.0);
        }
        else physical[a]=m.tx.motor[i]+(a>=14?90:0)-coordinate[a];
        const float measured=(m.tx.cmd_zero&(1<<i))?beforeZero:float(physical[a]+coordinate[a]); // stale full-duplex zero response
        if(i<6)m.rx.encoder[i]=measured;else m.rx.analog[i-6]=measured;
    }
    return Error::Ok;
}
static void tick(MotionControl& c,FtdiSpi& spi,SharedState& hw,double elapsed=0) {
    c.stageStart=MotionControl::Clock::now()-std::chrono::milliseconds(int(elapsed*1000));
    assert(c.tick(spi,hw));
}
static void home(MotionControl& c,FtdiSpi& spi,SharedState& hw,MotionControl::Mode kind) {
    c.start(kind);assert(c.view.procedure);
    int lastStage=-1, stageTicks=0;
    for(int i=0;i<200 && c.mode!=MotionControl::Mode::Idle;++i) {
        if(c.stage!=lastStage) {lastStage=c.stage;stageTicks=0;}
        const bool positionStage=kind==MotionControl::Mode::Eyes && (c.stage==4 || c.stage==8);
        tick(c,spi,hw,positionStage || ++stageTicks<=6?0:4.1);
    }
    assert(c.mode==MotionControl::Mode::Idle);
}
int main() {
    RobotState jaw;
    jaw_ik(jaw);assert(jaw.jaw_reachable && std::abs(jaw.servo_jaw_pitch)<1e-9);
    jaw.jaw.pitch=1;jaw_ik(jaw);assert(std::abs(jaw.servo_jaw_pitch+0.3266443541)<1e-6);
    SharedState hw;hardware=&hw;FtdiSpi spi;MotionControl c;
    c.view.inverted.fill(false);tick(c,spi,hw);
    c.view.offset[0]=2;c.view.offset[1]=-3;c.view.offset[2]=4;c.view.offset[3]=-2;
    c.command[8]=12;c.target[8]=12;c.view.offset[8]=3;
    home(c,spi,hw,MotionControl::Mode::Eyes);
    assert(physical[2]==23 && physical[3]==23); // bottom -7, then +30
    for(int a=0;a<4;++a) assert(c.view.offset[a]==0 && c.target[a]==0 && c.origin[a]==0 && c.view.zeroRevision[a]==1);
    assert(c.command[8]==12 && c.view.offset[8]==3 && c.view.zeroRevision[8]==0);
    assert(hw.esp2_eye.tx.cmd_zero==0 && hw.esp1_neck.tx.cmd_zero==0);
    assert(std::abs(physical[0])<1e-6 && std::abs(physical[1])<1e-6);
    assert(std::abs(c.command[0])<1e-6 && std::abs(c.command[2])<1e-6);
    c.view.offset[4]=2;c.view.offset[5]=-1;
    home(c,spi,hw,MotionControl::Mode::Jaw);
    assert(c.view.offset[4]==0 && c.view.offset[5]==0);
    assert(hw.esp2_eye.tx.cmd_zero==0);
    const auto eyesZero=c.view.zeroRevision;
    home(c,spi,hw,MotionControl::Mode::Tension);
    for(int a=8;a<14;++a) assert(c.view.offset[a]==0 && c.command[a]==0 && c.target[a]==0 && c.origin[a]==0 && c.view.zeroRevision[a]==1);
    for(int a=0;a<8;++a) assert(c.view.zeroRevision[a]==eyesZero[a]);
    assert(hw.esp1_neck.tx.cmd_zero==0);
    assert(std::abs(c.view.jawRange[0]-14)<1e-6 && physical[4]==-7);
    tick(c,spi,hw);assert(std::abs(c.view.position[4])<1e-6);
    c.jog(4,true,false);tick(c,spi,hw);assert(hw.esp2_eye.tx.cmd_jog==16 && hw.esp2_eye.tx.motor[4]==612);
    c.jog(4,true,true);tick(c,spi,hw);assert(hw.esp2_eye.tx.motor[4]==0 && c.mode==MotionControl::Mode::Idle);
    c.invert(0);c.jog(0,true,false);tick(c,spi,hw);assert(hw.esp2_eye.tx.motor[0]==-612);
    assert(c.view.sentValid[0] && c.view.sentJog[0] && c.view.sent[0]==-612);
    c.halt(spi,hw);assert(hw.esp2_eye.tx.motor[0]==0 && !c.view.connected);
    tick(c,spi,hw);c.start(MotionControl::Mode::Eyes);
    failTransfer=true;assert(!c.tick(spi,hw));assert(c.mode==MotionControl::Mode::Idle && !c.view.procedure);
    failTransfer=false;tick(c,spi,hw);c.start(MotionControl::Mode::Jaw);assert(c.stage==0);
    c.halt(spi,hw);tick(c,spi,hw);
    c.mode=MotionControl::Mode::Move;c.view.moving=true;c.used.fill(false);c.used[4]=true;c.target[4]=c.command[4]+20;
    failTransfer=true;assert(!c.tick(spi,hw));assert(c.mode==MotionControl::Mode::Move);
    failTransfer=false;tick(c,spi,hw);for(int n=0;n<1000 && c.mode==MotionControl::Mode::Move;++n) tick(c,spi,hw);assert(c.mode==MotionControl::Mode::Idle);
    RobotState pose;pose.corner_left.x=mouth_geometry::neutralX();pose.corner_right.x=-mouth_geometry::neutralX();
    pose.jaw.slide_left=3;pose.jaw.slide_right=5;
    assert(c.desired(pose));assert(c.target[4]==3 && c.target[5]==5);
    const auto previous=c.target;c.start(MotionControl::Mode::Jaw);assert(c.mode==MotionControl::Mode::Move);
    c.jog(4,true,false);assert(c.mode==MotionControl::Mode::Move);
    for(int n=0;n<1000 && c.mode==MotionControl::Mode::Move;++n) tick(c,spi,hw);
    pose.jaw.slide_left=1000;assert(!c.desired(pose));assert(c.target==previous);
    mouth_ik(pose);assert(std::abs(pose.servo_corner_left_a)<1e-6);
    c.jog(4,true,false);c.lastJog=MotionControl::Clock::now()-std::chrono::seconds(1);
    tick(c,spi,hw);assert(c.mode==MotionControl::Mode::Idle && hw.esp2_eye.tx.motor[4]==0);
    for(int a:{14,15}) {
        c.view.inverted[a]=false;c.command[a]=-10;c.target[a]=-10;c.view.position[a]=80;
        c.invert(a);
        assert(c.command[a]==10 && c.target[a]==10 && c.view.position[a]==100);
        tick(c,spi,hw);assert(c.view.sent[a]==-10 && c.view.position[a]==100);
        c.command[a]=0;tick(c,spi,hw);assert(c.view.sent[a]==0 && c.view.position[a]==90);
        c.command[a]=-10;tick(c,spi,hw);assert(c.view.sent[a]==10 && c.view.position[a]==80);
        c.jog(a,true,false);tick(c,spi,hw);assert(c.view.sent[a]==-390 && c.view.sentJog[a]);
        c.jog(a,false,false);tick(c,spi,hw);assert(c.view.sent[a]==-90);
    }
    c.mode=MotionControl::Mode::Idle;
    c.command.fill(0);c.target.fill(0);c.used.fill(true);c.view.maxSpeed.fill(10);
    c.target[0]=10;c.target[1]=20;c.view.maxSpeed[1]=5; // group time: 4 seconds
    c.target[4]=0.1;c.target[8]=10;c.target[14]=1;
    auto values=c.command;assert(!c.advanceGroups(values));
    assert(std::abs(values[0]-0.0825)<1e-9 && std::abs(values[1]-0.165)<1e-9);
    assert(values[4]==0.1 && std::abs(values[8]-0.33)<1e-9 && std::abs(values[14]-0.33)<1e-9);
    c.setMaxSpeed(3,7.5);MotionControl reloaded;assert(reloaded.view.maxSpeed[3]==7.5);
    c.setMaxSpeed(3,0);assert(c.view.maxSpeed[3]==7.5);
    const auto defaults=c.view;
    c.setHoming(0,820);c.setHoming(5,25);c.setHoming(10,3.5);
    c.setTensionPwm(0,-900);c.setTensionPwm(1,600);
    c.setTensionPhaseSeconds(0,0.8);c.setTensionPhaseSeconds(1,0.4);c.setTensionCycles(5);
    MotionControl savedHoming;
    assert(savedHoming.view.homing==c.view.homing);
    assert(savedHoming.view.tensionPwm==c.view.tensionPwm);
    assert(savedHoming.view.tensionPhaseSeconds==c.view.tensionPhaseSeconds);
    assert(savedHoming.view.tensionCycles==5);
    c.setHoming(0,5000);c.setHoming(10,-1);c.setTensionCycles(0);
    assert(c.view.homing[0]==820 && c.view.homing[10]==3.5 && c.view.tensionCycles==5);
    c.view=defaults;c.save();
    std::cout<<"motion_control tests passed, transfers="<<transfers<<'\n';
    c.mode=MotionControl::Mode::Idle;c.command[4]=3;c.view.offset[4]=0;
    c.adjustOffset(4,1);tick(c,spi,hw);assert(c.view.sent[4]==4);
    tick(c,spi,hw);assert(c.view.sent[4]==4); // No accumulation on repeated frames.
    c.jog(4,true,false);tick(c,spi,hw);assert(c.view.sent[4]==612);
    c.jog(4,false,false);tick(c,spi,hw);
    const double stopped=c.view.position[4];tick(c,spi,hw);
    assert(std::abs(c.view.position[4]-stopped)<1e-5); // No extra offset after jog.
}
