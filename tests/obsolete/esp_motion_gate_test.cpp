#include "motion_control.hpp"
#include <cassert>
#include <iostream>
static SharedState* hardware;
static std::array<EspRx,2> replies{};
static bool corrupt=false;
static int normalFrames=0;
static int neckBootFrames=30;
static int eyeSyncFrames=0;
FtdiSpi::~FtdiSpi() {}
FtdiSpi::Error FtdiSpi::transferEsp(EspModule& m) {
    const int i=&m==&hardware->esp2_eye?0:1;
    if(i==0 && m.tx.requests==esp_safety::Sync) ++eyeSyncFrames;
    if(i==1 && m.tx.requests==esp_safety::Sync && neckBootFrames>0) {
        --neckBootFrames;m.rx={};return Error::Ok;
    }
    m.rx=replies[i];
    if(corrupt && i==0 && m.tx.requests==0) m.rx.encoder[0]=1000000;
    auto& r=replies[i];r={};r.flags[1]=0x7f;r.flags[2]=m.tx.sequence;r.flags[3]=m.tx.requests;
    r.analog={90,90};
    if(m.tx.requests==0) ++normalFrames;
    return Error::Ok;
}
int main() {
    // Offset is a scheduled destination change, not a jump in the wire command.
    for(int axis=0;axis<16;++axis) {
        if(!esp_safety::active(axis)) continue;
        MotionControl trim;
        trim.initialized=true;trim.view.connected=true;
        trim.view.maxSpeed.fill(10.0);
        trim.view.inverted[axis]=true;
        trim.adjustOffset(axis,1);
        assert(trim.mode==MotionControl::Mode::Move);
        assert(trim.command[axis]==0 && trim.target[axis]==1);
        assert(trim.wireCommand(axis,0,false)==0);
        bool done=false;
        for(int step=0;step<10 && !done;++step) {
            auto values=trim.command;
            done=trim.advanceGroups(values);
            assert(values[axis]-trim.command[axis]<=10*MOTION_FRAME_MS/1000.0+1e-9);
            assert(trim.wireCommand(axis,values[axis],false)==-values[axis]);
            for(int other=0;other<16;++other) if(other!=axis) assert(values[other]==0);
            trim.command=values;
        }
        assert(done && trim.command[axis]==1);
        trim.mode=MotionControl::Mode::Idle;
        trim.adjustOffset(axis,-1);
        assert(trim.target[axis]==0 && trim.view.offset[axis]==0);
        trim.view.position[axis]=MotionControl::espOffset(axis)+0.5;
        assert(trim.measuredCommand(axis)==0.5);
    }
    SharedState hw;hardware=&hw;FtdiSpi spi;MotionControl c;
    c.beginEsp();
    for(int i=0;i<80 && !c.view.connected;++i) assert(c.tick(spi,hw));
    assert(c.view.connected && c.initialized && normalFrames==2);
    assert(eyeSyncFrames>=30); // Healthy peer remains serviced during the other's reboot.
    corrupt=true;assert(c.tick(spi,hw));
    assert(!c.view.connected && !c.initialized);
    assert(!c.espLinks[0].localError.empty());
    assert(c.espLinks[1].stoppedByPeer);
    assert(c.command[0]!=1000000);
    const int frames=normalFrames;
    for(int i=0;i<5;++i) assert(c.tick(spi,hw));
    assert(normalFrames==frames); // Fault polling never resumes motion.
    corrupt=false;c.beginEsp(0);
    for(int i=0;i<8 && !c.view.connected;++i) assert(c.tick(spi,hw));
    assert(c.view.connected);
    assert(c.mode==MotionControl::Mode::Idle);
    c.halt(spi,hw);assert(!c.view.connected);
    std::cout<<"ESP motion gate tests passed (simulated SPI only)\n";
}
