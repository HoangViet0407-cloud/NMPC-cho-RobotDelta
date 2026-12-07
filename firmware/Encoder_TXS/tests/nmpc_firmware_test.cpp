// Exercise the actual scheduler/commit path with the ARM peripherals replaced.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <string>
#include "systemConfig.h"
#include "../App/Libs/DeltaNMPC.h"
#define ENCODER_TXS_DEVICE_H
struct IrqGuard {};
struct StepJob { uint32_t pulses,hz; bool forward; const uint16_t *edges=nullptr; };
struct FakeMotor {
    struct Status { bool armed; };
    bool armed=true, busy=false;
    bool anyBusy() const { return busy; }
    bool fault() const { return false; }
    Status snapshot(int) const { return {armed}; }
    bool needsSetup(int,bool) const { return false; }
    bool start(uint8_t,const StepJob*);
} motor;
struct { bool motorReady=true; FakeMotor *motor=&::motor;
         uint32_t commandEpoch=0,stopEpoch=0; } dev;
uint32_t SystemCoreClock=160000000,clockValue=0,readCost=40;
struct Counter {
    operator uint32_t() const { clockValue+=readCost; return clockValue; }
};
struct { Counter CYCCNT; uint32_t CTRL=0; } dwt;
struct { uint32_t DEMCR=0; } core;
#define DWT (&dwt)
#define CoreDebug (&core)
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
void __DSB() {}
void __ISB() {}
bool homed=true;
int32_t position[3]{}; // Resting HOME is the encoder origin.
const int32_t contactCounts[3]={0,0,0};
unsigned bursts=0;
std::string messages;
void XX_write(const char *s) { messages+=s; }
void XX_dropQueuedCommands() {}
bool XX_homeBusy() { return false; }
bool XX_encodersAvailable(int) { return true; }
bool XX_homeReferences(int32_t *p) { if(p) memcpy(p,contactCounts,sizeof contactCounts); return homed; }
bool XX_startWorkSteps(uint8_t mask,const StepJob jobs[3]) { return motor.start(mask,jobs); }
void XX_stopMotorISR(bool) { ++dev.stopEpoch; motor.armed=false; homed=false; }
void XX_reportNMPC();
#include "../App/XX_nmpc.cpp"

// A scheduled NMPC batch as MultiAxisStep accepts it (no DIR setup owed in this fake).
void checkSchedule(const StepJob &job) {
    assert(job.edges && job.pulses<=maxBatchPulses && job.edges[0]>=1);
    for(uint32_t n=1;n<job.pulses;++n) assert(job.edges[n]>=job.edges[n-1]+stepPeriodUs);
    assert(job.edges[job.pulses-1]+stepHighUs<=batchWindowUs);
}
int64_t fakeSteps[3]{};   // signed STEP issued, b (up) positive like CNT
bool FakeMotor::start(uint8_t mask,const StepJob *jobs) {
    assert(armed && !busy);
    ++bursts;
    for(int i=0;i<3;++i) if(mask&(1<<i)) {
        assert(jobs[i].hz>=MOTOR_MIN_HZ && jobs[i].hz<=MOTOR_MAX_HZ);
        checkSchedule(jobs[i]);
        // 2.5 CNT per STEP: the encoder sees the nearest whole CNT of the cumulative STEP.
        const int64_t before=ArmTravel::stepsToCounts(fakeSteps[i]);
        fakeSteps[i]+=(jobs[i].forward?-1:1)*static_cast<int64_t>(jobs[i].pulses);
        position[i]+=static_cast<int32_t>(ArmTravel::stepsToCounts(fakeSteps[i])-before);
    }
    return true;
}
void tick(bool service=true) {
    clockValue+=SystemCoreClock/1000;
    XX_nmpcTickISR(position,clockValue);
    if(service) XX_serviceNMPC();
}
void armAgain() {
    dev.commandEpoch=dev.stopEpoch; homed=true; motor.armed=true; motor.busy=false;
}
int main() {
    clockValue=UINT32_MAX-10000U;
    XX_reportNMPC();
    assert(messages.find("M1/M2/M3 CAD legs=3,2,1")!=std::string::npos);
    {
        char want[64];
        snprintf(want,sizeof want,"upper CTHT angles (0.01 deg)=%ld,%ld,%ld",(long)ArmTravelLimits::upperSwitch[0],
                 (long)ArmTravelLimits::upperSwitch[1],(long)ArmTravelLimits::upperSwitch[2]);
        assert(messages.find(want)!=std::string::npos);
    }
    // Tables 52.3/53.8/54.8 deg (phone, 04/12/2026) minus the 4 deg clearance.
    assert(messages.find("effective down limits=4830,4980,5080")!=std::string::npos);
    assert(messages.find("=4830,4980,5080; table contact=5230,5380,5480")!=std::string::npos);
    XX_startNMPC(true); assert(!XX_nmpcBusy() && !bursts);
    // q3 draws around the @ target: LIVE without one is refused.
    path=DeltaNMPC::Path::Draw; messages.clear();
    XX_startNMPC(true);
    assert(!XX_nmpcBusy() && !bursts && messages.find("Need @ target (text centre")!=std::string::npos);
    path=DeltaNMPC::Path::Point;
    XX_startNMPC(false);
    for(int i=0;i<5010 && XX_nmpcBusy();++i) tick();
    assert(!XX_nmpcBusy() && messages.find("BENCH: ARRIVED")!=std::string::npos && !bursts);
    // q/x select the simulation's paths; invalid values keep the selection. A path needs no '@'
    // target and runs as BENCH from its start: 2 s (zero) approach, the path, ARRIVED at its end.
    messages.clear();
    XX_nmpcSelectPath('q',6); assert(path==DeltaNMPC::Path::Point);
    XX_nmpcSelectPath('x',0); XX_nmpcSelectPath('x',11); assert(pathCycles==3);
    XX_nmpcSelectPath('x',1); assert(pathCycles==1);
    XX_nmpcSelectPath('q',1); assert(path==DeltaNMPC::Path::Circle && messages.find("Move q1: circle r=60 mm")!=std::string::npos);
    XX_nmpcSelectPath('q',3);
    assert(path==DeltaNMPC::Path::Draw && messages.find("Move q3: draw UET 50 mm high")!=std::string::npos);
    assert(messages.find("No @ target: y needs @x,y,z first")!=std::string::npos);
    messages.clear(); XX_nmpcSelectPath('q',5);
    assert(path==DeltaNMPC::Path::Calib && messages.find("Move q5: calibration dots 5x5, 25 mm apart")!=std::string::npos);
    assert(messages.find("No @ target: y needs @x,y,z first (grid centre")!=std::string::npos);
    // BENCH without an @ target draws (and dots) around the defaultOrigin of its table.
    for(DeltaNMPC::Path p:{DeltaNMPC::Path::Circle,DeltaNMPC::Path::PickPlace,DeltaNMPC::Path::Draw,DeltaNMPC::Path::Calib}) {
        path=p; messages.clear();
        XX_startNMPC(false); assert(mode==Mode::Bench && moveFrames==200U+static_cast<unsigned>(lroundf(DeltaNMPC::pathDuration(p,1)/dt)));
        for(int i=0;i<static_cast<int>((moveFrames+settleFrames)*10+100) && XX_nmpcBusy();++i) tick();
        assert(!XX_nmpcBusy() && messages.find("BENCH: ARRIVED")!=std::string::npos && !bursts);
        assert(sample>=moveFrames+20 && sample<=moveFrames+25 && !reduced && !brakes);
    }
    // q4 (v10): pick-place between < A and > B, z may differ; =T,H sets ms per A-B-A and the lift above
    // the higher point. Points are checked on entry, the whole path after every change (no HOME needed),
    // and y / v refuse an unchecked or failing pick-place. BENCH runs it from A and ends at rest at A.
    {
        const std::string::size_type none=std::string::npos;
        messages.clear(); XX_nmpcSelectPath('q',4);
        assert(path==DeltaNMPC::Path::PickPlaceAB && messages.find("Move q4: pick-place between A (<x,y,z)")!=none);
        assert(messages.find("q4: enter A (pick) with <x,y,z")!=none);
        messages.clear(); XX_startNMPC(false);
        assert(!XX_nmpcBusy() && messages.find("q4: enter A (pick)")!=none);
        const int32_t high[3]={0,0,-300}, deep[3]={-30,40,-460}, pa[3]={-40,30,-440}, pb[3]={50,-20,-410};
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',high);
        assert(!pickSet[0] && messages.find("q4 A rejected")!=none);
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',deep);   // M1 past its 50 deg limit
        assert(!pickSet[0] && messages.find("q4 A rejected: M1 at")!=none);
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',pa);
        assert(pickSet[0] && messages.find("q4 A (pick) = -40,30,-440 mm stored")!=none && messages.find("q4: B missing")!=none);
        messages.clear(); XX_nmpcGeometry('>',nullptr); XX_nmpcGeometry('>',pa);
        assert(!pickSet[1] && messages.find("A and B must differ")!=none);
        messages.clear(); XX_nmpcGeometry('>',nullptr); XX_nmpcGeometry('>',pb);   // default 2000 ms, 40 mm
        assert(pickSet[1] && messages.find("q4 B (place) = 50,-20,-410 mm stored")!=none);
        assert(messages.find("q4 check OK: top z=-369 mm")!=none);
        const int32_t range[3]={300,30,0}, fast[3]={400,30,0}, tall[3]={2400,100,0}, odd[3]={2410,30,0}, used[3]={2400,30,0};
        messages.clear(); XX_nmpcGeometry('=',range);
        assert(messages.find("Unchanged")!=none && pick.period==2.0f && pick.lift==0.04f);
        messages.clear(); XX_nmpcGeometry('=',fast);   // 0.4 s per A-B-A: ~310 deg/s, above the q4 cap
        assert(messages.find("q4 check FAILED")!=none && messages.find("NMPC path: q4 joint speed above 150 deg/s")!=none);
        messages.clear(); XX_startNMPC(false); assert(!XX_nmpcBusy() && messages.find("NMPC path:")!=none);
        messages.clear(); XX_nmpcGeometry('=',tall);   // top 100 mm above B: beyond the CTHT
        assert(messages.find("q4 check FAILED")!=none);
        messages.clear(); XX_nmpcGeometry('=',odd);
        assert(pick.period==2.42f && messages.find("2420 ms per A-B-A (rounded to 20 ms)")!=none);
        messages.clear(); XX_nmpcGeometry('=',used);
        assert(pick.period==2.4f && pick.lift==0.03f && messages.find("q4 check OK: top z=-378 mm")!=none);
        XX_nmpcSelectPath('x',2);
        messages.clear(); XX_startNMPC(false);
        assert(mode==Mode::Bench && moveFrames==200U+480U);
        for(int i=0;i<static_cast<int>((moveFrames+settleFrames)*10+100) && XX_nmpcBusy();++i) tick();
        assert(!XX_nmpcBusy() && messages.find("BENCH: ARRIVED")!=none && !bursts);
        assert(sample>=moveFrames+20 && sample<=moveFrames+25 && !reduced && !brakes);
        messages.clear(); XX_reportNMPC();
        assert(messages.find("Move q4: pick-place A=(-40,30,-440) B=(50,-20,-410) mm, lift 30 mm")!=none);
        path=DeltaNMPC::Path::Point;
    }
    XX_nmpcSelectPath('x',3);
    const int32_t edge[]={ArmTravelLimits::upperSwitch[0],ArmTravelLimits::upperSwitch[1],ArmTravelLimits::upperSwitch[2]};
    DeltaNMPC::State goal={{34*rad,27*rad,32*rad},{}};
    DeltaNMPC::ModelOutput m; float zero[3]{};
    assert(DeltaNMPC::model(goal,zero,m));
    int32_t mm[3];
    for(int i=0;i<3;++i) mm[i]=lroundf(1000*m.tcp[i]);
    XX_nmpcGeometry('@',mm); assert(targetSet && path==DeltaNMPC::Path::Point);   // '@' = point move
    homed=false;
    XX_startNMPC(true); assert(!XX_nmpcBusy() && !bursts);
    homed=true;
    const int32_t invalidEdge[]={1600,5100,1600};
    XX_nmpcGeometry('%',invalidEdge);
    assert(memcmp(ArmTravel::edgeAngle,edge,sizeof edge)==0 && memcmp(ArmTravel::nominalEdge,edge,sizeof edge)==0);
    // A valid '%' sets the angles in use and the nominal ones a later HOME without a table count keeps
    // (GROUP_HOME v4); setting the defaults again restores both.
    const int32_t sessionEdge[]={1204,1087,1304};
    XX_nmpcGeometry('%',sessionEdge);
    assert(memcmp(ArmTravel::edgeAngle,sessionEdge,sizeof edge)==0 && memcmp(ArmTravel::nominalEdge,sessionEdge,sizeof edge)==0);
    XX_nmpcGeometry('%',edge);
    assert(memcmp(ArmTravel::edgeAngle,edge,sizeof edge)==0 && memcmp(ArmTravel::nominalEdge,edge,sizeof edge)==0);
    XX_startNMPC(true); assert(mode==Mode::Live);
    for(int i=0;i<3;++i) {
        assert(fabsf(limits.lo[cad[i]]/rad-edge[i]*0.01f)<0.0001f);
        assert(fabsf(limits.hi[cad[i]]/rad-ArmTravelLimits::lowerLimit[i]*0.01f)<0.0001f);
    }
    for(int i=0;i<5020 && XX_nmpcBusy();++i) tick();
    if(messages.find("LIVE: ARRIVED")==std::string::npos) {
        fprintf(stderr,"%s",messages.c_str());
        for(int i=0;i<3;++i) fprintf(stderr,"axis %d goal %f measured %f vcmd %f\n",
            i,target[cad[i]]/rad,edge[i]*0.01f+(contactCounts[i]-position[i])*countRad/rad,command.v[cad[i]]/rad);
    }
    assert(!XX_nmpcBusy() && bursts && messages.find("LIVE: ARRIVED")!=std::string::npos);
    DeltaNMPC::State measured{};
    constexpr int physicalToCad[3]={2,1,0};
    for(int i=0;i<3;++i) {
        assert(fabsf(startQ[physicalToCad[i]]-edge[i]*(rad/100)-contactCounts[i]*countRad)<1e-6f);
        measured.q[physicalToCad[i]]=edge[i]*(rad/100)+(contactCounts[i]-position[i])*countRad;
    }
    assert(DeltaNMPC::model(measured,zero,m));
    float error2=0;
    for(int i=0;i<3;++i) error2+=powf(m.tcp[i]-mm[i]*0.001f,2);
    assert(error2<=0.0005f*0.0005f);

    // Replay the work samples delivered by the HOME tick at the upper contact.
    position[0]=0; position[1]=1; position[2]=20;
    messages.clear(); XX_startNMPC(true);
    for(int ms=0;ms<5020 && XX_nmpcBusy();++ms) {
        int32_t workCounts[3];
        for(int i=0;i<3;++i) workCounts[i]=position[i]>0?0:position[i];
        clockValue+=SystemCoreClock/1000;
        XX_nmpcTickISR(workCounts,clockValue);
        XX_serviceNMPC();
    }
    if(messages.find("LIVE: ARRIVED")==std::string::npos) fprintf(stderr,"%s",messages.c_str());
    assert(messages.find("LIVE: ARRIVED")!=std::string::npos);

    const unsigned before=bursts;
    XX_startNMPC(true);
    for(int i=0;i<10;++i) tick(false);
    XX_stopMotorISR(false); XX_serviceNMPC(); XX_serviceNMPC();
    assert(!XX_nmpcBusy() && bursts==before);
    armAgain(); XX_startNMPC(true); homed=false; tick(); assert(!XX_nmpcBusy() && !motor.armed);
    armAgain(); XX_startNMPC(true);
    for(int i=0;i<20;++i) tick(false);
    XX_serviceNMPC(); assert(!XX_nmpcBusy() && missedSlots==1 && !motor.armed);
    armAgain(); XX_startNMPC(true);
    const int32_t prior=position[1];
    position[1]=contactCounts[1]-static_cast<int32_t>(ArmTravel::maxDownCounts(1)); tick(); assert(mode==Mode::Live);
    --position[1]; tick();
    assert(!XX_nmpcBusy() && !motor.armed && bursts==before); position[1]=prior;
    armAgain(); XX_startNMPC(true); readCost=160*8500;
    for(int i=0;i<12 && XX_nmpcBusy();++i) tick();
    assert(!XX_nmpcBusy() && !motor.armed && solverLate==1 && bursts==before);
    assert(messages.find("solver time budget, no checked plan")!=std::string::npos && budgetStops==1);
    const int32_t wrong[]={1,1,3}, overrideOrder[]={3,1,2};
    XX_nmpcGeometry('#',wrong); assert(!mapSet);
    XX_nmpcGeometry('#',overrideOrder);
    assert(mapSet && cad[0]==2 && cad[1]==0 && cad[2]==1);
    // Next quantised STEP on M2 must stay within the same physical limit after a CAD remap.
    // One STEP is 2.5 CNT: the travel check rounds it up to 3 CNT, two STEP to 5 CNT.
    memset(startQ,0,sizeof startQ); memset(edges,0,sizeof edges); memset(issued,0,sizeof issued);
    memset(trim,0,sizeof trim); memset(trimApplied,0,sizeof trimApplied);
    origin[0]=origin[2]=0; origin[1]=-(ArmTravel::maxDownCounts(1)-static_cast<int32_t>(ArmTravel::stepsToCounts(1)));
    State from{}, proposed{}; StepJob jobs[3]{}; int32_t nextIssued[3]{}; uint8_t mask=0;
    const float still[3]{};
    proposed.q[cad[1]]=stepRad;
    assert(buildJobs(from,still,proposed,true,jobs,nextIssued,mask) && mask==2);
    proposed.q[cad[1]]=2*stepRad;
    assert(!buildJobs(from,still,proposed,true,jobs,nextIssued,mask));
    // A held frame steps at once, maxBatchPulses edges stepPeriodUs apart; one more STEP exceeds the rate.
    memset(issued,0,sizeof issued); origin[1]=0; mask=0;
    proposed.q[cad[1]]=maxBatchPulses*stepRad;
    assert(buildJobs(from,still,proposed,true,jobs,nextIssued,mask) && jobs[1].pulses==maxBatchPulses && jobs[1].hz<=MOTOR_MAX_HZ);
    checkSchedule(jobs[1]);
    assert(jobs[1].edges[0]==1 && jobs[1].edges[maxBatchPulses-1]==1+(maxBatchPulses-1)*stepPeriodUs);
    proposed.q[cad[1]]=(maxBatchPulses+1)*stepRad; mask=0;
    assert(!buildJobs(from,still,proposed,true,jobs,nextIssued,mask));
    // Moving frame: each edge is where the command crosses the next half STEP. Constant speed
    // 2.5 STEP per frame from 0.2 STEP: boundaries 0.5/1.5/2.5 are reached at 1.2, 5.2, 9.2 ms.
    mask=0; memset(issued,0,sizeof issued);
    from.q[cad[1]]=0.2f*stepRad; from.v[cad[1]]=2.5f*stepRad/dt;
    proposed=advance(from,still,dt);
    assert(buildJobs(from,still,proposed,false,jobs,nextIssued,mask) && mask==2 && jobs[1].pulses==3);
    assert(jobs[1].edges[0]==1200 && jobs[1].edges[1]==5200 && jobs[1].edges[2]==9200);
    // Only an edge that would end after the window moves: 3.1 STEP per frame from 0.45 STEP
    // crosses 0.5/1.5/2.5/3.5 at 0.161, 3.387, 6.613 and 9.839 ms; the last one ends the window.
    mask=0; from.q[cad[1]]=0.45f*stepRad; from.v[cad[1]]=3.1f*stepRad/dt; proposed=advance(from,still,dt);
    assert(buildJobs(from,still,proposed,false,jobs,nextIssued,mask) && jobs[1].pulses==4);
    assert(jobs[1].edges[0]==161 && jobs[1].edges[1]==3387 && jobs[1].edges[2]==6613);
    assert(jobs[1].edges[3]==batchWindowUs-stepHighUs);
    // Accelerating from rest (0.6 STEP in the frame): u = 0.6 (t/dt)^2 crosses 0.5 at 9.129 ms.
    mask=0; from=State{}; float accel[3]{}; accel[cad[1]]=1.2f*stepRad/(dt*dt);
    proposed=advance(from,accel,dt);
    assert(buildJobs(from,accel,proposed,false,jobs,nextIssued,mask) && jobs[1].pulses==1 && jobs[1].edges[0]==9129);
    // The old measured 54 degree table pose is never an admissible target.
    armAgain();
    State tablePose={{54*rad,54*rad,54*rad},{}};
    assert(model(tablePose,zero,m));
    for(int i=0;i<3;++i) mm[i]=lroundf(1000*m.tcp[i]);
    XX_nmpcGeometry('@',mm); assert(targetSet);
    XX_startNMPC(true); assert(!XX_nmpcBusy() && messages.find("TCP exceeds joint travel")!=std::string::npos);
    // q3 around a reachable centre too low for the 118 x 50 mm text: the precheck refuses before any STEP.
    armAgain();
    const int32_t low[3]={0,-16,-470};
    XX_nmpcGeometry('@',low); assert(targetSet && path==DeltaNMPC::Path::Point);
    messages.clear(); XX_nmpcSelectPath('q',3);
    assert(path==DeltaNMPC::Path::Draw && messages.find("Text centre / paper z (CAD mm) = 0,-16,-470")!=std::string::npos);
    const unsigned drawBursts=bursts;
    messages.clear(); XX_startNMPC(true);
    assert(!XX_nmpcBusy() && bursts==drawBursts && messages.find("NMPC path: joint travel or model limits exceeded")!=std::string::npos);
    // q5 around the same low centre: the +/-50 mm grid leaves the travel there, refused before any STEP.
    armAgain();
    XX_nmpcGeometry('@',low); messages.clear(); XX_nmpcSelectPath('q',5);
    assert(path==DeltaNMPC::Path::Calib && messages.find("Grid centre / paper z (CAD mm) = 0,-16,-470")!=std::string::npos);
    messages.clear(); XX_startNMPC(true);
    assert(!XX_nmpcBusy() && bursts==drawBursts && messages.find("NMPC path: joint travel or model limits exceeded")!=std::string::npos);
    path=DeltaNMPC::Path::Point;
    // NMPC_CMD v12: every check before a move keeps a 0.5 deg safety margin per joint (checkMargin). q5 around
    // @0,-16,-420 (robot 04/12/2026: ball-joint tilt 12.99 deg planned, LIVE stopped half way) is refused before any
    // STEP; (-60,8,-462) has M1 at 48.03 deg, inside its 48.3 deg travel (table 52.3 - 4, 04/12/2026) but within the
    // margin: refused as a q4 point and as a LIVE @ target; (-60,8,-461) keeps it (M1 47.77 deg, 0.53 deg to spare).
    // (-60,8,-466), run on 02/12/2026 with the table taken as 54 deg, now puts M1 at 49.10 deg, past its travel.
    {
        const std::string::size_type none=std::string::npos;
        assert(fabsf(checkMargin/rad-0.5f)<1e-6f);
        const int32_t order[3]={3,2,1};                    // back to the robot's legs after the '#' remap above
        XX_nmpcGeometry('#',order); assert(mapSet && cad[0]==2 && cad[1]==1 && cad[2]==0);
        armAgain();
        const int32_t centre16[3]={0,-16,-420}, nearLower[3]={-60,8,-462}, justIn[3]={-60,8,-461}, ran0212[3]={-60,8,-466};
        XX_nmpcGeometry('@',centre16); XX_nmpcSelectPath('q',5);
        const unsigned marginBursts=bursts;
        messages.clear(); XX_startNMPC(true);
        assert(!XX_nmpcBusy() && bursts==marginBursts &&
               messages.find("limits exceeded at t=37950 ms (ball-joint tilt of the M3 rods; safety margin 0.5 deg per joint)")!=none);
        path=DeltaNMPC::Path::Point;
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',nearLower);
        assert(!pickSet[0] && messages.find("q4 A rejected: M1 at 4803 (0.01 deg), travel 1215..4780 with the 0.5 deg safety margin")!=none);
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',ran0212);
        assert(!pickSet[0] && messages.find("q4 A rejected: M1 at 4910 (0.01 deg), travel 1215..4780 with the 0.5 deg safety margin")!=none);
        messages.clear(); XX_nmpcGeometry('<',nullptr); XX_nmpcGeometry('<',justIn);
        assert(pickSet[0] && messages.find("q4 A (pick) = -60,8,-461 mm stored")!=none);
        path=DeltaNMPC::Path::Point;
        armAgain();
        XX_nmpcGeometry('@',nearLower); assert(targetSet && path==DeltaNMPC::Path::Point);
        messages.clear(); XX_startNMPC(true);
        assert(!XX_nmpcBusy() && bursts==marginBursts &&
               messages.find("NMPC: target fails the limits (M1 near its lower limit; safety margin 0.5 deg per joint)")!=none);
    }
    puts("PASS bench, full encoder-to-STEP point move, CAD permutation, STOP, CTHT, travel, deadline, solver budget"
         " and STEP edges at the command's half-STEP crossings, q/x path selection, BENCH circle, pick-place and UET drawing,"
         " q4 points, period and lift checked on entry and BENCH q4, q5 calibration dots (BENCH, refused off the travel),"
         " q3 needs the @ target and refuses a text that does not fit, 0.5 deg safety margin (q5 around @0,-16,-420,"
         " q4 point and @ target near the lower limit refused)");
}
