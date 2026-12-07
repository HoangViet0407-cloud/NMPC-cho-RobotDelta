// Closed-loop timing test: the real XX_nmpc.cpp frame loop against a plant that behaves
// like the robot measured on 26/11/2026, not an ideal one:
//  - solve + checks take SOLVE_US after the encoder sample (board log: solve 4.99 ms,
//    sample_to_update 5.6 ms); the batch built then is started by the next frame tick;
//  - each batch behaves like MultiAxisStep with a schedule: the rising edge of STEP n comes
//    edges[n] us after the frame tick (>= MOTOR_START_DELAY_US only after arm or a DIR change);
//  - the closed-loop CZ880 follows the issued STEP position with a first-order lag tau;
//  - 1600 STEP/rev: one STEP is 2.5 encoder CNT;
//  - optionally a slow part of the following error that builds with speed and relaxes slowly
//    after the STEP stop (creep, or overshoot with a negative gain), as the CZ880 with SW6 OFF.
// Regressions this catches:
//  - driver lag fed back into the plan (before 27/11/2026): DIR reversals, growing bursts,
//    "pulse rate" abort at tau = 20-40 ms, as on the robot;
//  - STEP packed after the solve + 3 ms DIR wait (before step 2): no more than ~5 STEP per
//    frame, so the far target below aborted;
//  - STEP spread evenly over the frame (before NMPC_CMD v4): at low speed a STEP could come
//    almost a frame early or late, up to ~1 STEP away from the command. Now every edge sits
//    where the command (replayed one frame later) crosses the next half STEP;
//  - at-rest trims taken while the driver still creeps (before NMPC_CMD v5): on the robot they
//    left arms up to 7.7 CNT off target and delayed ARRIVED (28/11/2026);
//  - plan from sample k tracking r(t_k) although it runs one frame later (before NMPC_CMD v6): the
//    issued STEP trailed the reference r(t) by one frame, up to ~2 STEP here (1.58 mm RMS in Simscape);
//  - circle and pick-place paths (NMPC_CMD v7): 2 s joint approach, then the simulation's TCP path
//    with direction reversals; the issued STEP must follow the path reference at the same time.
//  - q3 drawing (NMPC_CMD v8): the UET outlines around the @ target, stopping at every corner.
//  - q4 pick-place (NMPC_CMD v10) between two entered points at different z, from HOME.
//  - q5 calibration dots (NMPC_CMD v11): 5 x 5 dots 25 mm apart around the @ target, at rest on each.
// Experiments (NMPC_CMD v13): G1 the solver against the replayed reference on every move; G2 a joint speed
// cap active in the solver only, against the replay and a per-joint rate limiter, with the board's solve
// time per horizon step (budget stops); G4 the frame log against the firmware's own following error.
// NMPC_CMD v14: G2 with a model torque cap in the solver only, on the fast q4 run on the robot (0.8 s per A-B-A).
#define _CRT_SECURE_NO_WARNINGS
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include "systemConfig.h"
#include "../App/Libs/DeltaNMPC.h"
#define ENCODER_TXS_DEVICE_H
struct IrqGuard {};
struct StepJob { uint32_t pulses,hz; bool forward; const uint16_t *edges=nullptr; };
struct FakeMotor {
    struct Status { bool armed; };
    bool armed=true;
    bool anyBusy() const;
    bool fault() const { return false; }
    Status snapshot(int) const { return {armed}; }
    bool needsSetup(int axis,bool forward) const;
    bool start(uint8_t,const StepJob*);
} motor;
struct { bool motorReady=true; FakeMotor *motor=&::motor;
         uint32_t commandEpoch=0,stopEpoch=0; } dev;
uint32_t SystemCoreClock=160000000,clockValue=0,readCost=40;
struct Counter { operator uint32_t() const { clockValue+=readCost; return clockValue; } };
struct { Counter CYCCNT; uint32_t CTRL=0; } dwt;
struct { uint32_t DEMCR=0; } core;
#define DWT (&dwt)
#define CoreDebug (&core)
#define CoreDebug_DEMCR_TRCENA_Msk 1
#define DWT_CTRL_CYCCNTENA_Msk 1
void __DSB() {}
void __ISB() {}
std::string messages;
void XX_write(const char *s) { messages+=s; }
void XX_dropQueuedCommands() {}
bool XX_homeBusy() { return false; }
bool XX_encodersAvailable(int) { return true; }
bool XX_homeReferences(int32_t *edgesOut) { if(edgesOut) memset(edgesOut,0,3*sizeof(int32_t)); return true; }
bool XX_startWorkSteps(uint8_t mask,const StepJob jobs[3]) { return motor.start(mask,jobs); }
void XX_stopMotorISR(bool) { ++dev.stopEpoch; motor.armed=false; }
void XX_reportNMPC();
#include "../App/XX_nmpc.cpp"

constexpr double SOLVE_US=5600;  // measured sample_to_update on the NUCLEO-F446RE
// Board solve time for the G2 cases: every DWT read costs one horizon step of the NUCLEO (one plan of 20 steps
// took 4.42-4.60 ms on the robot, 30/11/2026), so a solve that tries more candidates meets the 7.5 ms budget
// as there; the sample is stamped BOARD_OVERHEAD_US earlier (sample_to_update was 5.12-5.45 ms).
constexpr uint32_t BOARD_STEP_CYCLES=215U*160U;
constexpr double BOARD_OVERHEAD_US=400;
constexpr double countsPerStepD=static_cast<double>(cntNum)/cntDen;   // 2.5
// Frame command as XX_nmpc planned it: replayed by the batch started at the next frame tick.
struct Frame { bool valid=false; State from{}, to{}; int32_t trim[3]{}; };
struct Plant {
    double nowUs=0, startUs=0, frameUs=0, tau=0;   // startUs: last 1 ms tick; frameUs: last frame tick
    double creepGain=0, creepTau=0, creep[3]{}, lastIssued[3]{};   // slow following error [s], [s], CNT
    struct Batch { bool busy=false, setup=false; double startUs=0, nextUs=0, endUs=0; uint32_t left=0, index=0;
                   int sign=0, stepSign=0; uint16_t edges[maxBatchPulses]{}; } axis[3];
    bool setup[3]={true,true,true}, forward[3]={true,true,true};  // MultiAxisStep after init/arm
    double issuedCounts[3]{}, shaftCounts[3]{}, lastEdgeUs[3]={-1e9,-1e9,-1e9};
    int32_t encoder[3]{}, steps[3]{};      // steps: issued STEP in XX_nmpc's sign (f = +1)
    int lastSign[3]{};
    unsigned reversals=0, maxPerFrame=0, maxStep=0, lastPulses[3]{};
    double minSpacingUs=1e9, maxTrackError=0, maxTrackErrorAll=0;
    double refStartUs=-1, maxRefError=0;   // frame tick of sample 0; |issued STEP - r(t)| while moving
    int64_t maxLagCounts=0;
    Frame replay;                          // frame whose command the running batches replay
} plant;
bool FakeMotor::anyBusy() const {
    for(const auto &b:plant.axis) if(b.busy && plant.nowUs<b.endUs) return true;
    return false;
}
bool FakeMotor::needsSetup(int i,bool forward) const { return plant.setup[i] || plant.forward[i]!=forward; }
bool FakeMotor::start(uint8_t mask,const StepJob *jobs) {
    assert(armed && !anyBusy());
    for(int i=0;i<3;++i) {
        const unsigned pulses=(mask&(1<<i))?jobs[i].pulses:0;
        const unsigned change=pulses>plant.lastPulses[i]?pulses-plant.lastPulses[i]:plant.lastPulses[i]-pulses;
        if(change>plant.maxStep) plant.maxStep=change;
        plant.lastPulses[i]=pulses;
        auto &b=plant.axis[i];
        b.setup=false;
        if(!pulses) continue;
        assert(jobs[i].hz>=MOTOR_MIN_HZ && jobs[i].hz<=MOTOR_MAX_HZ && jobs[i].edges);
        // The schedule MultiAxisStep accepts: setup wait, minimum spacing, inside the window.
        const bool settle=needsSetup(i,jobs[i].forward);
        assert(jobs[i].edges[0]>=(settle?MOTOR_START_DELAY_US:1U));
        for(unsigned n=1;n<pulses;++n) assert(jobs[i].edges[n]>=jobs[i].edges[n-1]+stepPeriodUs);
        assert(jobs[i].edges[pulses-1]+stepHighUs<=batchWindowUs);
        plant.setup[i]=false; plant.forward[i]=jobs[i].forward;
        memcpy(b.edges,jobs[i].edges,pulses*sizeof b.edges[0]);
        b.busy=true; b.setup=settle; b.left=pulses; b.index=0; b.startUs=plant.startUs;
        b.sign=jobs[i].forward?-1:1; b.stepSign=jobs[i].forward?1:-1;
        b.nextUs=b.startUs+b.edges[0];
        b.endUs=b.startUs+b.edges[pulses-1]+stepHighUs;
        if(plant.lastSign[i] && plant.lastSign[i]!=b.sign) ++plant.reversals;
        plant.lastSign[i]=b.sign;
        if(pulses>plant.maxPerFrame) plant.maxPerFrame=pulses;
    }
    return true;
}
// Point reference of DeltaNMPC::reference at continuous time t after sample 0, in STEP.
// After the 2 s approach a path follows DeltaNMPC::pathPoint (checked against the simulation in
// nmpc_test), here at the exact time rather than on the 10 ms grid of the plan.
double referenceSteps(int i,double t) {
    const int j=cad[i];
    if(path!=Path::Point && t>approachFrames*static_cast<double>(dt)) {
        PathPoint point; Ref ref;
        pathPoint(path,pathCycles,static_cast<float>(t-approachFrames*static_cast<double>(dt)),point,drawOrigin,&pick);
        const bool ok=jointReference(point,ref); assert(ok);
        return (static_cast<double>(ref.x.q[j])-startQ[j])/stepRad;
    }
    const double r=fmin(fmax(t/2.0,0.0),1.0), h=r*r*r*(10+r*(6*r-15));
    return (static_cast<double>(approachQ[j])-startQ[j])*h/stepRad;
}
// Command of the replayed frame in STEP, as XX_nmpc schedules it. A held (settled) frame ends
// with exactly zero velocity and steps at its start; otherwise constant acceleration.
double commandSteps(int i,double tauUs) {
    const Frame &f=plant.replay;
    const int j=cad[i];
    double q=f.to.q[j];
    if(f.to.v[j]!=0.0f) {
        const double t=tauUs*1e-6, acc=(f.to.v[j]-f.from.v[j])/dt;
        q=f.from.q[j]+t*(f.from.v[j]+0.5*t*acc);
    }
    return (q-startQ[j])/stepRad+f.trim[i];
}
void plantStep(double dtUs) {
    plant.nowUs+=dtUs;
    for(int i=0;i<3;++i) {
        auto &b=plant.axis[i];
        while(b.left && plant.nowUs>=b.nextUs) {
            const double spacing=b.nextUs-plant.lastEdgeUs[i];
            if(spacing<plant.minSpacingUs) plant.minSpacingUs=spacing;
            plant.lastEdgeUs[i]=b.nextUs;
            plant.issuedCounts[i]+=b.sign*countsPerStepD; plant.steps[i]+=b.stepSign;
            --b.left; ++b.index;
            if(b.left) b.nextUs=b.startUs+b.edges[b.index];
        }
        if(b.busy && !b.left && plant.nowUs>=b.endUs) b.busy=false;
        // Slow settling: creep follows creepGain x issued speed with creepTau, then relaxes to 0.
        const double speed=(plant.issuedCounts[i]-plant.lastIssued[i])/(dtUs*1e-6);
        plant.lastIssued[i]=plant.issuedCounts[i];
        if(plant.creepTau>0) plant.creep[i]+=(plant.creepGain*speed-plant.creep[i])*(1-exp(-dtUs*1e-6/plant.creepTau));
        const double goal=plant.issuedCounts[i]-plant.creep[i];
        double &shaft=plant.shaftCounts[i];
        shaft=plant.tau<=0?goal:shaft+(goal-shaft)*(1-exp(-dtUs*1e-6/plant.tau));
        plant.encoder[i]=static_cast<int32_t>(lround(shaft));
        const int64_t lag=static_cast<int64_t>(llround(fabs(plant.issuedCounts[i]-shaft)));
        if(lag>plant.maxLagCounts) plant.maxLagCounts=lag;
        // STEP issued so far against the command it replays. Not judged while a DIR/ENA setup
        // delays the batch or in the frame end, where edges may move early to finish in time.
        const double tau=plant.nowUs-plant.frameUs;
        if(plant.replay.valid) {
            const double error=fabs(plant.steps[i]-commandSteps(i,tau));
            if(error>plant.maxTrackErrorAll) plant.maxTrackErrorAll=error;
            const bool judged=!b.setup && tau<=batchWindowUs-stepHighUs-stepPeriodUs;
            if(judged && error>plant.maxTrackError) plant.maxTrackError=error;
            // Issued STEP against the reference at the same time, in the same part of the frame:
            // with the one-frame lead the batch replays r(t) itself (half a STEP of rounding plus
            // the plan's tracking error).
            const double t=(plant.nowUs-plant.refStartUs)*1e-6;
            if(judged && plant.refStartUs>=0 && t<=(moveFrames+1)*static_cast<double>(dt)) {
                const double refError=fabs(plant.steps[i]-referenceSteps(i,t));
                if(refError>plant.maxRefError) plant.maxRefError=refError;
            }
        }
    }
}
struct Case { int32_t mm[3]; double tauMs; int32_t heldAboveEdge[3]; double creepGain=0, creepTau=0;
              Path path=Path::Point; unsigned cycles=1; bool fast=false;
              Source source=Source::Solver; double capDegS=0; bool boardSolve=false; double torqueCapNm=0; };
using Trace=std::vector<std::array<int32_t,3>>;   // issued STEP after every committed frame
// Largest joint reference acceleration [rad/s^2] and speed [rad/s] of the selected path, every frame.
void pathMaxRates(float &maxA,float &maxV) {
    maxA=maxV=0;
    const unsigned frames=static_cast<unsigned>(lroundf(pathDuration(path,pathCycles,&pick)/dt));
    for(unsigned n=0;n<=frames;++n) {
        PathPoint point; Ref ref;
        pathPoint(path,pathCycles,n*dt,point,drawOrigin,&pick);
        if(jointReference(point,ref))
            for(int j=0;j<3;++j) { maxA=fmaxf(maxA,fabsf(ref.a[j])); maxV=fmaxf(maxV,fabsf(ref.x.v[j])); }
    }
}
// TCP error [m] of the encoder pose against the target.
float tcpError(const float goal[3]) {
    State measured{};
    for(int i=0;i<3;++i) measured.q[cad[i]]=ArmTravel::edgeAngle[i]*(rad/100)-plant.encoder[i]*countRad;
    ModelOutput m; const float zero[3]{};
    assert(model(measured,zero,m));
    float error2=0;
    for(int i=0;i<3;++i) error2+=powf(m.tcp[i]-goal[i],2);
    return sqrtf(error2);
}
void run(const Case &c,Trace *trace=nullptr) {
    plant=Plant{}; plant.tau=c.tauMs*1e-3; plant.creepGain=c.creepGain; plant.creepTau=c.creepTau;
    // An arm resting a few CNT above its switch edge at HOME (allowed up to
    // HOME_HELD_UP_TOLERANCE_COUNTS): the HOME tick reports it on the edge (CNT 0).
    for(int i=0;i<3;++i) plant.issuedCounts[i]=plant.shaftCounts[i]=plant.lastIssued[i]=c.heldAboveEdge[i];
    dev=decltype(dev){}; motor=FakeMotor{}; messages.clear();
    XX_nmpcGeometry('@',c.mm); assert(targetSet);
    path=c.path; pathCycles=c.cycles;        // '@' selects a point move; a path case overrides it
    source=c.source; speedCap=static_cast<float>(c.capDegS)*rad; torqueCap=static_cast<float>(c.torqueCapNm);
    readCost=c.boardSolve?BOARD_STEP_CYCLES:40;
    XX_startNMPC(true); assert(mode==Mode::Live);
    const uint32_t solveCycles=static_cast<uint32_t>(SystemCoreClock/1000000U*(c.boardSolve?BOARD_OVERHEAD_US:SOLVE_US));
    Frame planned;
    const int msLimit=static_cast<int>((moveFrames+settleFrames)*10+1000);   // 30 s for a point move
    for(int ms=0; ms<msLimit && XX_nmpcBusy(); ++ms) {
        for(int k=0;k<10;++k) plantStep(100);
        clockValue+=SystemCoreClock/1000;
        plant.startUs=plant.nowUs;               // a queued batch is started by this frame tick
        int32_t reported[3];
        for(int i=0;i<3;++i) reported[i]=plant.encoder[i]>0?0:plant.encoder[i]; // HOME tick projection
        const bool frameTick=divider==9;          // XX_nmpcTickISR runs the frame on its 10th tick
        if(frameTick) for(auto &b:plant.axis) b.setup=false;
        // Stamping the sample SOLVE_US earlier makes XX_nmpc see the board's solve time.
        XX_nmpcTickISR(reported,clockValue-solveCycles);
        if(frameTick) { plant.replay=planned; plant.frameUs=plant.nowUs; }   // the last plan replays from here
        const unsigned before=sample; State from=command;
        XX_serviceNMPC();
        if(sample!=before) {
            // Sample 0 starts the command at the measured pose, at rest.
            if(!before) { memcpy(from.q,startQ,sizeof from.q); memset(from.v,0,sizeof from.v); plant.refStartUs=plant.frameUs; }
            // The frame's command starts at frameFrom: the command state, or the clamp's slope as velocity.
            for(int j=0;j<3;++j) assert(frameFrom.q[j]==from.q[j] && (source==Source::Clamp || frameFrom.v[j]==from.v[j]));
            planned.valid=true; planned.from=frameFrom; planned.to=command;
            memcpy(planned.trim,trimApplied,sizeof planned.trim);   // the trim part in the command
            if(trace) trace->push_back({issued[0],issued[1],issued[2]});
        }
    }
    readCost=40;
    // Final pose from the encoder, as the firmware's arrival check sees it, and after the driver
    // has settled for 3 s more without STEP (a wrong trim shows up only then).
    float goal[3]={c.mm[0]*0.001f,c.mm[1]*0.001f,c.mm[2]*0.001f};
    if(c.path!=Path::Point) {
        PathPoint end; pathPoint(c.path,c.cycles,pathDuration(c.path,c.cycles,&pick),end,drawOrigin,&pick);
        memcpy(goal,end.p,sizeof goal);
    }
    const float arrivedError=tcpError(goal);
    for(int k=0;k<30000;++k) plantStep(100);
    const float restError=tcpError(goal);
    char setting[96]="";
    if(runExperiment) snprintf(setting,sizeof setting,"[%s, cap %.0f deg/s, torque cap %.2f N*m] ",sourceName(runSource),
                               c.capDegS,c.torqueCapNm);
    printf("%s%s@%d,%d,%d tau=%2.0f ms held=%d,%d,%d: %s after %u frames | max STEP/frame %u, change %u, ",setting,
           c.path==Path::Circle?"circle x2 (q1) ":(c.path==Path::PickPlace?"pick-place x2 (q2) ":
           (c.path==Path::Draw?"draw UET (q3) ":(c.path==Path::PickPlaceAB?"pick-place A/B x2 (q4) ":
           (c.path==Path::Calib?"calibration dots (q5) ":"")))),
           c.mm[0],c.mm[1],c.mm[2],c.tauMs,c.heldAboveEdge[0],c.heldAboveEdge[1],c.heldAboveEdge[2],outcome,sample,
           plant.maxPerFrame,plant.maxStep);
    printf("min spacing %.0f us, |STEP-command| %.3f (all %.3f), |STEP-r(t)| %.3f, DIR reversals %u, max lag %lld CNT, "
           "trim %d,%d,%d, TCP error at ARRIVED / settled %.3f / %.3f mm\n",
           plant.minSpacingUs,plant.maxTrackError,plant.maxTrackErrorAll,plant.maxRefError,plant.reversals,
           static_cast<long long>(plant.maxLagCounts),trim[0],trim[1],trim[2],arrivedError*1000,restError*1000);
    if(strcmp(outcome,"ARRIVED")!=0) fputs(messages.c_str(),stderr);
    assert(strcmp(outcome,"ARRIVED")==0);
    const bool onPath=c.path!=Path::Point;
    // A fast q4 near its joint speed cap: its batches change, and a reversal inside a frame overshoots,
    // as much as its reference accelerates (a*dt^2 and a*dt^2/8 in STEP), above the slow paths below.
    // Its frame ends are dense too: STEP due after the batch window (the last ~0.5 ms) move early,
    // packed stepPeriodUs apart, so judged edges may lead the command by rate*(that end + period) - 1.
    double fastAcc=0, fastLead=0;
    if(c.fast) {
        float maxA, maxV;
        pathMaxRates(maxA,maxV);
        fastAcc=maxA*static_cast<double>(dt)*dt/stepRad;
        const double rate=maxV/stepRad*1e-6, end=dt*1e6-(batchWindowUs-stepHighUs);   // STEP/us, us
        fastLead=fmax(0.0,rate*(end+stepPeriodUs)-1);
    }
    path=Path::Point;                    // later cases: point moves again
    source=Source::Solver; speedCap=0; torqueCap=0;   // and the default command source, no caps
    // A cap active in the solver or the clamp (the torque cap: the solver only): the command leaves the reference
    // on purpose (G2, judged by the caller); the STEP must still follow the command.
    const bool capped=(c.capDegS>0 && c.source!=Source::Replay) || (c.torqueCapNm>0 && c.source==Source::Solver);
    if(!onPath) assert(plant.reversals==0);   // HOME -> point is monotonic on every axis (paths reverse)
    if(!capped) assert(plant.maxStep<=(c.fast?static_cast<unsigned>(ceil(fastAcc))+2U:(onPath?3U:2U)));
                                         // smooth batches: rounding alone can change one by 2 STEP
                                         // (a trim enters the command 1 STEP per frame)
    assert(plant.minSpacingUs>=stepPeriodUs);
    // Each STEP lands where the replayed command crosses the half STEP: never more than half a
    // STEP (plus 1 us edge rounding) between the issued count and the continuous command. A path
    // reverses an axis inside a frame, where one batch has one DIR: the command's excursion beyond
    // its turning point, at most a*dt^2/8 = 0.19 STEP at the paths' 341 deg/s^2, is not followed.
    const double reversal=c.fast?fastAcc/8+fastLead+0.01:(onPath?0.2:0);
    assert(plant.maxTrackError<=0.5+0.01+reversal);
    // The issued STEP follow r(t) at the same time, not r(t - 10 ms): one frame of lag is 1.8 STEP
    // at the 4 deg/s peak of the -380 mm move and ~22 STEP towards -460 mm.
    if(!capped) assert(plant.maxRefError<=0.5+0.05+reversal);
    assert(arrivedError<=0.0005f);
    // The driver ends on the issued STEP: only the hidden HOME offset is trimmed, and only while
    // the arm stands still. A residual below trimMinCounts may stay while the TCP is in tolerance.
    for(int i=0;i<3;++i) {
        assert(trim[i]>=0 && fabs(c.heldAboveEdge[i]-trim[i]*countsPerStepD)<trimMinCounts+0.5);
        if(!c.heldAboveEdge[i]) assert(trim[i]==0);   // nothing static to correct
        assert(trimApplied[i]==trim[i]);
    }
    // Settled on the target's nearest STEP; trims chasing the creep left 0.10-0.21 mm (v4), and trims
    // are refused above when nothing static is held. With a held HOME offset and a creeping driver
    // the offset is trimmed (M3: 8-9 STEP) while residuals below trimMinCounts stay as long as the TCP
    // is in tolerance: 0.068 mm with 14 deg switches, 0.065 mm with the encoder-measured angles.
    assert(restError<=0.00012f);
    const bool heldOffset=c.heldAboveEdge[0] || c.heldAboveEdge[1] || c.heldAboveEdge[2];
    // Nothing to trim: ARRIVED as soon as the TCP is in tolerance (v4: up to 263 frames here,
    // 468 on the robot). A real HOME offset waits a standstill window and ramps in.
    if(c.creepTau>0 && !heldOffset) assert(sample<=240);
}
// o and / (NMPC_CMD v13): the settings are checked on entry and refused while a run is busy.
void checkExperimentKeys() {
    const auto none=std::string::npos;
    messages.clear();
    XX_nmpcExperiment('o',3); assert(source==Source::Solver && messages.find("Unchanged")!=none);
    XX_nmpcExperiment('/',4); XX_nmpcExperiment('/',338); assert(speedCap==0 && !experiment());
    messages.clear();
    XX_nmpcExperiment('/',337); assert(speedCap==337*rad && experiment());
    XX_nmpcExperiment('o',2); assert(source==Source::Clamp);
    assert(messages.find("NMPC EXPERIMENT: command source clamp; joint speed cap 337 deg/s for the solver and the clamp,"
                         " the checks before and during a run keep 337.5 deg/s.")!=none);
    mode=Mode::Live; XX_nmpcExperiment('o',0); mode=Mode::Idle;
    assert(source==Source::Clamp && messages.find("NMPC busy: unchanged.")!=none);
    messages.clear();
    XX_nmpcExperiment('o',0); XX_nmpcExperiment('/',0); assert(!experiment());
    assert(messages.find("NMPC command source: solver (default), joint speed limit 337.5 deg/s.")!=none);
    assert(messages.find("^<0.01 N*m> torque cap.")!=none);
    // ^ (NMPC_CMD v14): model torque cap of the solver in 0.01 N*m, 10..818 (the motor limit) or 0.
    messages.clear();
    XX_nmpcExperiment('^',9); XX_nmpcExperiment('^',819); assert(torqueCap==0 && !experiment());
    assert(messages.find("^<0.01 N*m>: model torque cap 10..818 (0.10..8.18 N*m), ^0 = none. Unchanged.")!=none);
    messages.clear();
    XX_nmpcExperiment('^',85); assert(fabsf(torqueCap-0.85f)<1e-6f && experiment());
    assert(messages=="NMPC EXPERIMENT: model torque cap 0.85 N*m for the solver only (each step's acceleration scaled to"
                     " keep it); the checks before and during a run keep 8.18 N*m. ^0 removes it.\r\n");
    mode=Mode::Live; XX_nmpcExperiment('^',0); mode=Mode::Idle; assert(torqueCap>0);
    XX_nmpcExperiment('^',0); assert(torqueCap==0 && !experiment());
    messages.clear(); XX_dumpNMPCLog(); assert(messages=="Frame log empty: run y or v first.\r\n");
}

// G1: the solver against the replayed reference (r at node 1, the acceleration of node 0) on the same move.
// With no limit active and the exact model the solver returns the reference: the STEP issued after every
// frame agree to the rounding of one STEP, and both arrive.
void compareWithReplay(Case c) {
    Trace solved, replayed;
    c.source=Source::Solver; run(c,&solved);
    const unsigned solvedFrames=sample;
    c.source=Source::Replay; run(c,&replayed);
    assert(replayFrames==sample && maxEvaluations==0 && capFrames==0);
    int worst=0; size_t differing=0;
    const size_t n=std::min(solved.size(),replayed.size());
    for(size_t k=0;k<n;++k) {
        int d=0;
        for(int i=0;i<3;++i) d=std::max(d,std::abs(solved[k][i]-replayed[k][i]));
        worst=std::max(worst,d); differing+=d>0;
    }
    printf("G1 %s: ARRIVED after %u (solver) / %u (replay) frames; issued STEP differ in %zu of %zu frames,"
           " by at most %d STEP; replay max |command-reference| %.4f deg\n",
           c.path==Path::Point?"point":c.path==Path::Circle?"q1":c.path==Path::PickPlace?"q2":c.path==Path::Draw?"q3":
           c.path==Path::PickPlaceAB?"q4":"q5",solvedFrames,sample,differing,n,worst,maxReferenceLag/rad);
    assert(worst<=1);
}

// G2: a joint speed cap below the path's peak, active in the solver only (every check keeps 337.5 deg/s),
// with the board's solve time per horizon step. Against the replayed reference, which ignores the cap,
// and the per-joint rate limiter (clamp). The solver runs twice: with the board's time per horizon step (the
// 7.5 ms budget stops the search as on the NUCLEO) and with no time limit (every candidate checked).
void constrained(Path p,unsigned cycles,double cap) {
    struct Run { Source source; bool board; } runs[]={{Source::Replay,true},{Source::Solver,true},{Source::Solver,false},
                                                       {Source::Clamp,true}};
    for(const Run &r:runs) {
        const Source s=r.source;
        Case c{{-18,-40,-380},5.0,{0,0,0}};
        c.path=p; c.cycles=cycles; c.source=s; c.capDegS=cap; c.boardSolve=r.board;
        run(c);
        printf("G2 %s cap %.0f deg/s %-6s%s: ARRIVED after %u frames, max joint speed %.1f deg/s, frames above the cap %u,"
               " max |command-reference| %.2f deg, max TCP distance %.2f mm, max speed change %.1f deg/s per frame,"
               " max STEP change %u per frame, solve max %u us, budget stops %u, reduced %u, brake %u\n",
               p==Path::Circle?"q1":"q2",cap,sourceName(s),r.board?"":" (no time limit)",sample,maxCommandSpeed/rad,
               capFrames,maxReferenceLag/rad,maxTcpDeviation*1000,maxSpeedChange/rad,plant.maxStep,
               static_cast<unsigned>(solveTime.max),budgetStops,reduced,brakes);
        assert(tcpMeasured);
        if(s==Source::Replay) assert(capFrames>0 && maxCommandSpeed>cap*rad);   // the path needs more than the cap
        else assert(capFrames==0 && maxCommandSpeed<=cap*rad+1e-4f && solverLate==0);
    }
}

// G2 with a torque cap (NMPC_CMD v14): the fast level q4 pair run on the robot (02/12/2026) at 0.8 s per A-B-A,
// 2 cycles, whose model torque peaks at 1.04 N*m with 0.64 N*m to hold it; the cap holds in the solver only (every
// check keeps 8.18 N*m). Against the replay, which ignores it. The solver runs with the board's solve time per
// horizon step and with no time limit. A cap too close to the holding torque is refused before the run.
void torqueCapped(double cap) {
    pick=PickPlace{{-0.05f,0.02f,-0.43f},{0.05f,-0.02f,-0.43f},0.04f,0.8f};
    pickSet[0]=pickSet[1]=true;
    {
        dev=decltype(dev){}; motor=FakeMotor{}; messages.clear();
        const int32_t start[3]={-50,20,-430};
        XX_nmpcGeometry('@',start); path=Path::PickPlaceAB; pathCycles=2; torqueCap=0.7f;
        XX_startNMPC(true);
        const size_t at=messages.find("NMPC: torque cap 0.70 N*m too low: holding this move takes 0.");
        assert(mode==Mode::Idle && at!=std::string::npos);
        printf("G2 q4 0.8 s torque cap 0.70 N*m refused before the run: %s",messages.substr(at).c_str());
        torqueCap=0; path=Path::Point;
    }
    struct Run { Source source; bool board; } runs[]={{Source::Replay,true},{Source::Solver,true},{Source::Solver,false}};
    for(const Run &r:runs) {
        Case c{{-50,20,-430},5.0,{0,0,0}};
        c.path=Path::PickPlaceAB; c.cycles=2; c.fast=true; c.source=r.source; c.torqueCapNm=cap; c.boardSolve=r.board;
        run(c);
        unsigned flagged=0;
        for(unsigned k=0;k<logCount;++k) flagged+=(frameLog[k].flags&4)!=0;
        printf("G2 q4 0.8 s torque cap %.2f N*m %-6s%s: ARRIVED after %u frames, max model torque %.3f N*m (M%d), frames"
               " above the cap %u, frames scaled %u, max |command-reference| %.2f deg, max TCP distance %.2f mm, max joint"
               " speed %.1f deg/s, max speed change %.1f deg/s per frame, max STEP change %u per frame, solve max %u us,"
               " budget stops %u, reduced %u, brake %u, max following %.1f CNT\n",cap,sourceName(r.source),
               r.board?"":" (no time limit)",sample,maxTorque,torqueMotor+1,torqueFrames,scaledFrames,maxReferenceLag/rad,
               maxTcpDeviation*1000,maxCommandSpeed/rad,maxSpeedChange/rad,plant.maxStep,
               static_cast<unsigned>(solveTime.max),budgetStops,reduced,brakes,
               std::max({maxFollowing[0],maxFollowing[1],maxFollowing[2]})/static_cast<double>(cntDen));
        assert(torqueMeasured && !logTruncated && flagged==scaledFrames);
        if(r.source==Source::Replay) assert(torqueFrames>0 && maxTorque>cap && scaledFrames==0);
        else assert(torqueFrames==0 && maxTorque<=cap+0.001 && scaledFrames>0 && solverLate==0);
    }
}

// G4: the frame log of a LIVE run holds every frame; its STEP are the ones issued two frames earlier, its
// following error is the firmware's own, and * prints it as CSV (to $NMPC_LOG_OUT if set, for the PC tools).
void checkFrameLog() {
    Trace trace;
    run({{-18,-40,-460},20.0,{0,0,0}},&trace);
    assert(logCount==sample && !logTruncated && trace.size()==logCount);
    for(int i=0;i<3;++i) {
        int64_t worst=0;
        for(unsigned k=0;k<logCount;++k) {
            const FrameRecord &r=frameLog[k];
            assert(r.kind==0 && r.steps[i]==(k<2?0:trace[k-2][i]));
            const int64_t f=static_cast<int64_t>(r.down[i])*cntDen-static_cast<int64_t>(r.steps[i])*cntNum;
            worst=std::max(worst,f<0?-f:f);
        }
        assert(worst==maxFollowing[i]);
        assert(std::abs(frameLog[logCount-1].cmd[i]-8*issued[i])<=4 && (frameLog[logCount-1].flags&1));
    }
    messages.clear(); XX_dumpNMPCLog();
    size_t lines=0;
    for(char ch:messages) lines+=ch=='\n';
    assert(lines==logCount+5 && messages.rfind("LOG begin NMPC_CMD v14 frame log: LIVE q0, source solver",0)==0);
    assert(messages.find("\r\nk,solve_us,update_us,kind,flags,cand,evals,step1,")!=std::string::npos);
    assert(messages.size()>=9 && messages.compare(messages.size()-9,9,"LOG end\r\n")==0);
    if(const char *out=getenv("NMPC_LOG_OUT")) {
        FILE *f=fopen(out,"wb");
        if(f) { fputs(messages.c_str(),f); fclose(f); printf("frame log written to %s\n",out); }
    }
    printf("G4 frame log: %u frames, following error from the log = the firmware's (max %.1f/%.1f/%.1f CNT),"
           " CSV %zu bytes\n",logCount,maxFollowing[0]/2.0,maxFollowing[1]/2.0,maxFollowing[2]/2.0,messages.size());
}
int main() {
    setvbuf(stdout,nullptr,_IONBF,0);   // keep the case lines when an assert aborts
    checkExperimentKeys();
    // The three targets run on the robot (26/11/2026) and one off-axis point, all from HOME.
    const int32_t targets[][3]={{-18,-40,-380},{-18,-40,-390},{-18,-40,-400},{-14,-40,-380}};
    for(const auto &t:targets)
        for(double tau:{0.0,10.0,20.0,40.0,80.0}) run({{t[0],t[1],t[2]},tau,{0,0,0}});
    // A far point needs 12 STEP per frame: more than the packed timing could emit (~5 in the
    // 0.65 ms left after solve + DIR wait, at 800 STEP/rev). Above tau = 40 ms its driver lag
    // passes the fixed 200 CNT following limit, a supervision threshold to tune once the real
    // lag is logged ('i' prints the largest following error of a run).
    for(double tau:{0.0,10.0,20.0,40.0}) run({{-18,-40,-460},tau,{0,0,0}});
    // Arms held above the edge at HOME (M3 by the full 20 CNT tolerance, M1 by 1 CNT).
    for(double tau:{0.0,40.0}) run({{-18,-40,-390},tau,{1,0,HOME_HELD_UP_TOLERANCE_COUNTS}});
    // Slow driver settling as with SW6 OFF on the robot (following errors 10-30 CNT): part of the
    // following error relaxes slowly after the stop, creeping behind (gain > 0, 0.8 s) or returning
    // from an overshoot (gain < 0, 0.4 s). With the v4 trim these cases trimmed 1-3 STEP while the
    // arm still moved, ended up to 0.21 mm off and once reversed DIR.
    const int32_t creepTargets[][3]={{-18,-40,-390},{-18,-40,-460},{10,-26,-480},{-66,-50,-390}};
    for(const auto &t:creepTargets) {
        run({{t[0],t[1],t[2]},20.0,{0,0,0},0.008,0.8});
        run({{t[0],t[1],t[2]},20.0,{0,0,0},-0.008,0.4});
    }
    run({{-18,-40,-390},20.0,{0,0,HOME_HELD_UP_TOLERANCE_COUNTS},0.008,0.8});
    // The simulation's paths (q1 circle, q2 pick-place, 2 turns / cycles) from HOME. Up to 58 deg/s:
    // a driver lag above ~20 ms would pass the 200 CNT following limit (the robot lagged ~5 ms).
    for(Path p:{Path::Circle,Path::PickPlace})
        for(double tau:{0.0,10.0,20.0}) {
            Case c{{-18,-40,-380},tau,{0,0,0}};
            c.path=p; c.cycles=2;
            run(c);
        }
    // q3 drawing around its default centre (0, -16, -420) mm, the @ target: ~12 deg/s, corners at rest.
    for(double tau:{0.0,20.0}) {
        Case c{{0,-16,-420},tau,{0,0,0}};
        c.path=Path::Draw;
        run(c);
    }
    // q4 pick-place between two entered points at different z, the pair of path_table.h: A (-40, 30,
    // -440), B (50, -20, -410) mm, lift 30 mm above B, 2.4 s per A-B-A, 2 cycles from HOME, ends at A.
    pick=PickPlace{{-0.04f,0.03f,-0.44f},{0.05f,-0.02f,-0.41f},0.03f,2.4f};
    pickSet[0]=pickSet[1]=true;
    for(double tau:{0.0,10.0,20.0}) {
        Case c{{-40,30,-440},tau,{0,0,0}};
        c.path=Path::PickPlaceAB; c.cycles=2;
        run(c);
    }
    // q5 calibration dots around (0, -8, -420) mm, the @ target: pen down and at rest on each of the 25 dots.
    for(double tau:{0.0,20.0}) {
        Case c{{0,-8,-420},tau,{0,0,0}};
        c.path=Path::Calib;
        run(c);
    }
    // q4 fast: the level pair run on the robot (02/12/2026) at 1.2 s per A-B-A (~96 deg/s, as run there)
    // and at 0.8 s (~144 deg/s, ~64 STEP per frame, near the 150 deg/s cap), with a few-ms driver lag.
    for(float period:{1.2f,0.8f}) {
        pick=PickPlace{{-0.05f,0.02f,-0.43f},{0.05f,-0.02f,-0.43f},0.04f,period};
        for(double tau:{0.0,5.0}) {
            Case c{{-50,20,-430},tau,{0,0,0}};
            c.path=Path::PickPlaceAB; c.cycles=2; c.fast=true;
            run(c);
        }
    }
    // NMPC_CMD v13 experiments: G4 frame log, G1 solver = replayed reference, G2 speed cap active in the solver.
    checkFrameLog();
    {
        Case point{{-18,-40,-460},5.0,{0,0,0}};
        compareWithReplay(point);
        for(Path p:{Path::Circle,Path::PickPlace}) { Case c{{-18,-40,-380},5.0,{0,0,0}}; c.path=p; c.cycles=2; compareWithReplay(c); }
        Case draw{{0,-16,-420},5.0,{0,0,0}}; draw.path=Path::Draw; compareWithReplay(draw);
        assert(logTruncated && logCount==logCapacity);   // 3894 frames: the log keeps the first 30 s
        pick=PickPlace{{-0.04f,0.03f,-0.44f},{0.05f,-0.02f,-0.41f},0.03f,2.4f};
        Case ab{{-40,30,-440},5.0,{0,0,0}}; ab.path=Path::PickPlaceAB; ab.cycles=2; compareWithReplay(ab);
        Case dots{{0,-8,-420},5.0,{0,0,0}}; dots.path=Path::Calib; compareWithReplay(dots);
    }
    constrained(Path::Circle,2,20);     // q1 peaks at 31.5 deg/s
    constrained(Path::PickPlace,2,40);  // q2 peaks near 60 deg/s
    torqueCapped(0.85);                 // q4 0.8 s peaks at 1.04 N*m of model torque (NMPC_CMD v14)
    puts("PASS NMPC with 5.6 ms solve and lagging closed-loop driver: arrives without DIR reversals,"
         " every STEP edge within half a STEP of the replayed command, the issued STEP within half a STEP"
         " of the reference at the same time; a HOME offset up to the held"
         " tolerance is trimmed at rest, a creeping or overshooting driver is never trimmed; G1 replayed reference = solver,"
         " G2 speed cap kept by the solver and the clamp, G2 torque cap kept by the solver, G4 frame log = the firmware's"
         " following error");
}
