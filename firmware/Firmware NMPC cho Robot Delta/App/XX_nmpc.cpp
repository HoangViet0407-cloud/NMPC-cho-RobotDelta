#include "device.h"
#include "Libs/ArmTravel.h"
#include "Libs/DeltaNMPC.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace {
using namespace DeltaNMPC;
enum class Mode : uint8_t { Idle, Bench, Live, Report };
volatile Mode mode=Mode::Idle;
const char * volatile outcome="not run";
volatile bool pending=false, computing=false;
volatile uint32_t epoch=0, stamp=0, missedSlots=0;
volatile int32_t frameCounts[3]{};
unsigned divider=0;
uint32_t cyclesPerUs=0;
bool mapSet=true, targetSet=false, lastLive=false;
// Top view: M1 bottom = CAD 3, M2 right = CAD 2, M3 left = CAD 1 (params/RobotDelta_JointTravel.m).
int cad[3]={ArmTravelLimits::motorToCad[0],ArmTravelLimits::motorToCad[1],ArmTravelLimits::motorToCad[2]};
float target[3]{}, tcpGoal[3]{}, startQ[3]{};
// Move selected with q: Point = the '@' target; Circle / PickPlace = the simulation's TCP paths
// (DeltaNMPC::pathPoint), pathCycles turns or A-B-A cycles (x); Draw = the text outlines of
// DrawPath.h around drawOrigin, the '@' target (z = TCP height with the pen on the paper; q3, v8).
// Every move first reaches its start
// in joint space like a point move (approachFrames, DeltaNMPC::reference), then follows the path;
// target is the joint pose at the end, where ARRIVED is judged as for a point.
Path path=Path::Point;
unsigned pathCycles=3;
constexpr unsigned maxPathCycles=10;
constexpr unsigned approachFrames=200;   // 2 s joint quintic, the duration in DeltaNMPC::reference
constexpr unsigned settleFrames=300;     // ARRIVED may take 3 s more after the reference ends
unsigned moveFrames=approachFrames;      // frames until the reference ends: approach + path
float approachQ[3]{};                    // joint goal of the approach: the point, or the path start
float drawOrigin[3]{};                   // Draw: text centre [m] = @ target (BENCH without one: default)
// q4 (NMPC_CMD v10): pick-place between the points entered with < (A, pick) and > (B, place), whose z
// may differ; =T,H sets the period of one A-B-A cycle [ms] and the lift above the higher point [mm].
// Each point is checked when entered, the whole path by pathAllowed() after every change and again
// before every run.
PickPlace pick=pickDefault;
bool pickSet[2]{};                       // A, B entered and valid
constexpr int32_t pickPeriodMinMs=400, pickPeriodMaxMs=20000, pickLiftMaxMm=100;
// q4 joint speed cap [rad/s], stricter than the STEP-rate limit of the solver (337.5 deg/s): with a
// user-set period the reference could otherwise approach the 200 CNT following limit. 120 deg/s at
// first; 150 deg/s since q4 ran smoothly on the robot (02/12/2026) up to 96 deg/s with following
// errors growing ~0.38 CNT per deg/s (18 CNT at 58 deg/s, 35 CNT at 96 deg/s: ~55 CNT expected at
// 150 deg/s) and sample-to-update <= 5.86 ms.
constexpr float pickSpeedMax=150*rad;
// Safety margin of every check before a move (NMPC_CMD v12, 04/12/2026): a path, a q4 point or the @
// target must keep all limits with each joint off its reference by up to checkMargin either way
// (DeltaNMPC::referenceLimit). A run checks the measured state (encoder angles) against the plain limits
// every frame, so a path planned right at a limit stopped half way: q5 around @0,-16,-420 planned the
// ball-joint tilt at 12.99 deg (limit 13), and LIVE stopped "measured trajectory violates bounds" at the
// 21st dot with following errors of only 6.5-11.5 CNT (04/12/2026); near that limit the tilt changes up
// to ~1.55 deg per deg of joint error. 0.5 deg = 56 CNT: the following error expected at the q4 cap of
// 150 deg/s (35 CNT measured at 96 deg/s), 3x the largest of the v9 runs (18 CNT). Every path and point
// run so far keeps it; (-60, 8, -466) only just (M2 0.504 deg above its lower limit). The 2 s joint
// approach to a move's start is not part of the check; the run still supervises it.
constexpr float checkMargin=0.5f*rad;
// Smallest joint margins [rad] (motor index) and largest joint speed [rad/s] of the last
// pathAllowed() pass, and the highest TCP z [m] on it. pathHold: the largest model torque [N*m] at zero
// acceleration on it (gravity and speed terms), which a torque cap cannot scale (NMPC_CMD v14).
float pathLoMargin=0, pathHiMargin=0, pathSpeed=0, pathTopZ=0, pathHold=0;
int pathLoMotor=0, pathHiMotor=0, pathHoldMotor=0;
float previousQ[3]{},encoderSpeed[3]{};
int32_t edges[3]{}, origin[3]{}, issued[3]{};
State command;
Limits limits;
Solver solver;
Ref refs[horizon+1];
unsigned sample=0,dwell=0,reduced=0,brakes=0,solverLate=0,cycleLate=0;
struct Timing {
    uint64_t total=0; uint32_t max=0, n=0;
    void add(uint32_t us) { total+=us; ++n; if(us>max) max=us; }
    uint32_t mean() const { return n?static_cast<uint32_t>(total/n):0; }
};
Timing solveTime,cycleTime;
struct HorizonFaultAxis {
    int32_t workCnt, expectedCnt;
    float marginCounts, velocityDegS;
};
HorizonFaultAxis faultAxes[3]{};
unsigned faultSolve=0;
void recordCycle(uint32_t us) { cycleTime.add(us); cycleLate+=us>=10000U; }
constexpr float countRad=360*rad/(ENC_COUNTS_PER_MOTOR_REV*ENC_GEAR_RATIO);
// One STEP = cntNum/cntDen encoder CNT (1600 STEP/rev: 5/2). Errors below are kept in 1/cntDen CNT.
constexpr int32_t cntNum=ArmTravel::stepCountsNum, cntDen=ArmTravel::stepCountsDen;
constexpr float stepRad=countRad*cntNum/cntDen;
// STEP stream: the batch built in frame k is queued and started by the frame tick k+1, so the
// driver replays frame k's command one frame later. Each STEP is placed where that continuous
// command crosses the next half-STEP boundary (28/11/2026). The previous even spread over the
// frame made STEP gaps jump 10/20/30 ms at low speed: slight shaking at start and stop. Before
// that, a burst packed after the solve + 3 ms DIR wait (26/11/2026).
constexpr uint32_t batchWindowUs=9500;   // last edge + HIGH before tick k+2 (ISR margin)
static_assert(MOTOR_START_DELAY_US<batchWindowUs && batchWindowUs<10000U,
              "a STEP batch (with or without the DIR setup LOW) must end inside its 10 ms frame");
// Rising edges at least one period at MOTOR_MAX_HZ apart; HIGH as MultiAxisStep (1 tick = 1 us).
constexpr uint32_t stepPeriodUs=(MOTOR_COUNTER_HZ+MOTOR_MAX_HZ-1U)/MOTOR_MAX_HZ;
constexpr uint32_t stepHighUs=stepPeriodUs-stepPeriodUs/2U;
constexpr uint32_t maxBatchPulses=(batchWindowUs-stepHighUs-1U)/stepPeriodUs+1U;
static_assert(maxBatchPulses<=MOTOR_SCHEDULE_PULSES,"MultiAxisStep schedule buffer too small");
// Planned edges (us after the tick that starts the batch). Written only while nothing is queued:
// the tick copies them into MultiAxisStep before it releases the next sample.
uint16_t edgeUs[3][maxBatchPulses]{};
int32_t workEdge[maxBatchPulses]{};
int32_t startedIssued[3]{};          // cumulative STEP handed to the timers (frame tick)
volatile int32_t frameIssued[3]{};   // cumulative STEP completed at the frame sample
StepJob queuedJobs[3]{};
int32_t queuedIssued[3]{};
uint8_t queuedMask=0;
volatile bool queued=false;
// Solver time: the Budget stops Solver::solve from starting another horizon step after
// solverBudgetUs (overrun <= one step, ~2 model evaluations); solverHardLimitUs stays as backstop.
constexpr uint32_t solverBudgetUs=7500, solverHardLimitUs=8000;
// The plan made from sample k runs one frame later (queued, started by tick k+1), so it must follow
// the reference from t_k+dt: node j uses r(t_k+(referenceLeadFrames+j)*dt). Without the lead the arm
// trailed r(t) by one frame (Simscape pick-place 2 s: 1.58 mm RMS TCP error, before 30/11/2026).
constexpr unsigned referenceLeadFrames=1;
static_assert(solverBudgetUs<solverHardLimitUs,"budget must leave room before the hard limit");
uint32_t cycleCounter() { return DWT->CYCCNT; }
unsigned budgetStops=0, maxEvaluations=0;
// At-rest STEP trim (see XX_serviceNMPC): only after a true standstill, then all at once.
constexpr unsigned trimWaitFrames=30;   // 300 ms with every encoder within +-trimStillCounts
constexpr int32_t trimStillCounts=1;    // CNT around the first sample of the standstill window
constexpr int32_t trimMinCounts=5;      // static offset corrected while the TCP is in tolerance
constexpr int32_t trimMaxSteps=(HOME_HELD_UP_TOLERANCE_COUNTS*cntDen+cntNum-1)/cntNum+1;
int32_t trim[3]{};           // STEP decided per motor to remove a static encoder offset
int32_t trimApplied[3]{};    // part of trim already in the command: ramps 1 STEP per frame
int32_t stillRef[3]{};       // encoder sample that started the standstill window
unsigned restFrames=0;       // frames of the current standstill window
int64_t maxFollowing[3]{};   // largest |encoder - issued STEP| of the run, 1/cntDen CNT
uint32_t elapsedUs(uint32_t from) { return (DWT->CYCCNT-from)/cyclesPerUs; }

// Experiments (NMPC_CMD v13, 05/12/2026; G1/G2 of the thesis review). o<N> sets where each frame's command
// comes from: 0 = the solver (default); 1 = replay: the reference itself, next = r at node 1 with the frame's
// acceleration from node 0, which the solver returns whenever no limit is active (G1 baseline); 2 = clamp:
// the reference rate-limited per joint to the solver's speed limit, linear inside the frame (G2 baseline).
// /<deg/s> caps the joint speed of the solver and of the clamp only (0 = off): every check before and during
// a run keeps the plain limits, so the cap can be active without the run being refused (G2).
// ^<0.01 N*m> (NMPC_CMD v14) caps the model joint torque of the solver only (0 = off): DeltaNMPC scales each
// candidate step's acceleration to keep it (Limits::torque) and uses gentler gains (10x acceleration weight);
// the checks keep the motor limit of 8.18 N*m. SIL, q4 at 0.8 s (peak 1.04 N*m): 0.85 N*m runs with the
// command up to 1.90 deg behind the reference; 0.80 N*m stops at the first path frame, at rest.
enum class Source : uint8_t { Solver=0, Replay=1, Clamp=2 };
Source source=Source::Solver, runSource=Source::Solver;   // set now / used by the last run
float speedCap=0, runCap=0;   // rad/s, 0 = off
float torqueCap=0, runTorqueCap=0;   // N*m, 0 = off
// A torque cap must leave this much [N*m] above the torque that holds the move (gravity and speed terms at
// zero acceleration, which no scaling removes) for the solver to accelerate and stop.
constexpr float torqueHoldRoom=0.1f;
Limits solveLimits;           // limits with the caps: the solver (speed and torque) and the clamp (speed)
State frameFrom;              // start of the last frame's command (q, v): command, or the clamp's slope
bool experiment() { return source!=Source::Solver || speedCap>0 || torqueCap>0; }
bool runExperiment=false;     // the last run was one
Path runPath=Path::Point;     // move of the last run
const char *sourceName(Source s) { return s==Source::Replay?"replay":s==Source::Clamp?"clamp":"solver"; }
// The command against the reference of the last run, every source: largest joint speed at a frame end,
// frames above the solver's speed limit, largest |command - reference| at the node the command reaches,
// largest velocity change in one frame (a jump at the frame start for the clamp, a*dt otherwise) and, in an
// experiment only (two more FK per frame), the largest TCP distance between command and reference.
float maxCommandSpeed=0, maxReferenceLag=0, maxSpeedChange=0, maxTcpDeviation=0;
int speedMotor=0, lagMotor=0;
unsigned capFrames=0, replayFrames=0, clampFrames=0;
bool tcpMeasured=false;
// Torque (NMPC_CMD v14), experiment runs only (one more model evaluation per frame): the largest model torque
// at the start of a frame's command (its state with the frame's acceleration, the sample the cap holds), frames
// above the torque cap and frames whose command the cap scaled.
float maxTorque=0;
int torqueMotor=0;
unsigned torqueFrames=0, scaledFrames=0;
bool torqueMeasured=false;
// Frame log (G4): one record per committed frame of the last run (y or v), kept in RAM and printed by * as
// CSV once the robot is idle. Motor order; STEP and CNT count from the first sample, + = down.
struct FrameRecord {
    uint16_t solveUs, updateUs;   // solve (or replay / clamp) time; sample to update
    uint8_t kind;                 // 0 tracking, 1 reduced, 2 braking (solver), 3 replay, 4 clamp
    uint8_t flags;                // 1 = held position (settled), 2 = solver stopped by its time budget,
                                  // 4 = the torque cap scaled the command (v14)
    uint8_t candidates, evaluations;
    int16_t steps[3];             // STEP completed at the encoder sample: the driver's input then
    int16_t down[3];              // CNT moved down since the first sample (LIVE; 0 in BENCH)
    int16_t cmd[3], ref[3];       // command after the frame and the reference at that node, 1/8 STEP from the start
};
constexpr unsigned logCapacity=3000;   // 30 s of frames, 96 kB of the 128 kB RAM
FrameRecord frameLog[logCapacity];
unsigned logCount=0;
bool logTruncated=false;
int16_t saturate16(float v) { return static_cast<int16_t>(lroundf(fminf(fmaxf(v,-32767.0f),32767.0f))); }
int16_t saturate16(int64_t v) { return static_cast<int16_t>(v>32767?32767:(v<-32767?-32767:v)); }
uint16_t saturateU16(uint32_t v) { return static_cast<uint16_t>(v>65535U?65535U:v); }

// Reference of move sample n (n counts from the first sample, lead included): the joint approach,
// then the TCP path from its start; both hold their end. False only for an unreachable path point,
// which pathAllowed() rules out before a run.
bool moveReference(unsigned n,Ref &ref) {
    if(path==Path::Point || n<=approachFrames) { reference(startQ,approachQ,n,ref); return true; }
    PathPoint point;
    pathPoint(path,pathCycles,(n-approachFrames)*dt,point,drawOrigin,&pick);
    return jointReference(point,ref);
}

void finish(const char *reason,bool fault) {
    IrqGuard lock;
    if(mode!=Mode::Live && mode!=Mode::Bench) return;
    if(fault && mode==Mode::Live && epoch==dev.stopEpoch) XX_stopMotorISR(false);
    outcome=reason; pending=false; computing=false; queued=false; mode=Mode::Report;
}

// Rising edges of one axis for this frame, us after the tick that starts the batch.
// u(t)=u0+du*t+d2u*t*t/2 is the frame's command in STEP (t = 0..dt); STEP n is due at the first
// t where u passes the half-STEP boundary from+sign*(n+1/2). Then the first edge waits >= first
// (DIR/ENA setup), edges stay >= stepPeriodUs apart and the last one ends inside the window.
// Only edges that cannot be on time move: the setup wait and a dense frame end. False if the
// STEP cannot all fit (rate limit).
bool scheduleEdges(float u0,float du,float d2u,int32_t from,int32_t to,int32_t first,uint16_t *edge) {
    const int32_t sign=to>from?1:-1, pulses=sign*(to-from);
    if(pulses<=0 || pulses>static_cast<int32_t>(maxBatchPulses)) return false;
    const float b=sign*du, a=0.5f*sign*d2u, ahead=sign*(u0-from);
    float earliest=0;
    for(int32_t n=0;n<pulses;++n) {
        const float c=ahead-(n+0.5f);   // < 0: boundary not reached at t = 0
        float t=0;
        if(c<0) {
            // Smallest positive root of a*t^2+b*t+c, cancellation-free; none in this frame: its end.
            const float disc=b*b-4*a*c, den=disc>=0?b+sqrtf(disc):-1;
            t=den>0?-2*c/den:dt;
        }
        t=fminf(fmaxf(t,earliest),dt); earliest=t;
        const int32_t due=lroundf(t*1e6f);
        const int32_t minimum=n?workEdge[n-1]+static_cast<int32_t>(stepPeriodUs):first;
        workEdge[n]=due>minimum?due:minimum;
    }
    int32_t limit=static_cast<int32_t>(batchWindowUs-stepHighUs);
    for(int32_t n=pulses-1;n>=0;--n) {
        if(workEdge[n]>limit) workEdge[n]=limit;
        limit=workEdge[n]-static_cast<int32_t>(stepPeriodUs);
    }
    if(workEdge[0]<first) return false;
    for(int32_t n=0;n<pulses;++n) edge[n]=static_cast<uint16_t>(workEdge[n]);
    return true;
}

bool buildJobs(const State &from,const float acc[3],const State &next,bool hold,
               StepJob jobs[3],int32_t nextIssued[3],uint8_t &mask) {
    // The batch replays this frame's command (from + acc, or a held position) during the next
    // frame; a DIR change or the first batch after arm waits MOTOR_START_DELAY_US first.
    // Use absolute positions relative to the initial encoder sample: sub-STEP commands accumulate.
    for(int i=0;i<3;++i) {
        const int j=cad[i];
        nextIssued[i]=lroundf((next.q[j]-startQ[j])/stepRad)+trimApplied[i];
        const int32_t delta=nextIssued[i]-issued[i];
        const int64_t downFromEdge=static_cast<int64_t>(edges[i])-origin[i]+ArmTravel::stepsToCounts(nextIssued[i]);
        if(!ArmTravel::within(i,downFromEdge)) return false;
        if(!delta) continue;
        const bool forward=delta>0;   // f = down = negative CNT
        const int32_t first=dev.motor->needsSetup(i,forward)?static_cast<int32_t>(MOTOR_START_DELAY_US):1;
        // Command in STEP over the frame. A held frame (or an at-rest trim) steps at its start.
        const float u0=((hold?next.q[j]:from.q[j])-startQ[j])/stepRad+trimApplied[i];
        if(!scheduleEdges(u0,hold?0:from.v[j]/stepRad,hold?0:acc[j]/stepRad,
                          issued[i],nextIssued[i],first,edgeUs[i])) return false;
        const uint32_t pulses=static_cast<uint32_t>(forward?delta:-delta);
        const uint32_t rate=(pulses*1000000U+batchWindowUs-1)/batchWindowUs;   // reported only
        jobs[i]={pulses,rate<MOTOR_MIN_HZ?MOTOR_MIN_HZ:(rate>MOTOR_MAX_HZ?MOTOR_MAX_HZ:rate),forward,edgeUs[i]};
        mask|=1U<<i;
    }
    return true;
}

// The whole path, checked once before a run at every frame: the FK-verified lower branch, joint
// travel, speed, acceleration, geometry and torque of the reference. Sets the approach goal (path
// start), the end pose and moveFrames.
int motorOfLeg(int j) { for(int i=0;i<3;++i) if(cad[i]==j) return i; return 0; }

// The limit a referenceLimit() check failed, with the motor of its CAD leg.
void limitText(Limit hit,int leg,char *why,size_t size) {
    const int m=motorOfLeg(leg)+1;
    switch(hit) {
    case Limit::Acceleration: snprintf(why,size,"M%d joint acceleration",m); break;
    case Limit::Upper: snprintf(why,size,"M%d near its CTHT",m); break;
    case Limit::Lower: snprintf(why,size,"M%d near its lower limit",m); break;
    case Limit::Speed: snprintf(why,size,"M%d joint speed",m); break;
    case Limit::Tilt: snprintf(why,size,"ball-joint tilt of the M%d rods",m); break;
    case Limit::Link: snprintf(why,size,"arm-rod angle at M%d",m); break;
    case Limit::Torque: snprintf(why,size,"M%d torque",m); break;
    default: snprintf(why,size,"no FK solution near M%d",m); break;
    }
}
// checkMargin in tenths of a degree, for the messages.
long marginTenths() { return lroundf(checkMargin/rad*10); }

// Path sample n of frames: reachable, within limits; keeps the smallest margins and the top z.
bool pathSampleAllowed(unsigned n,unsigned frames) {
    PathPoint point; Ref ref; float q[3];
    pathPoint(path,pathCycles,n*dt,point,drawOrigin,&pick);
    if(!(inverse(point.p,q) && jointReference(point,ref))) {
        XX_write("NMPC path: TCP unreachable on the lower CAD branch.\r\n"); return false;
    }
    for(int j=0;j<3;++j) if(q[j]!=ref.x.q[j]) { XX_write("NMPC path: inconsistent leg angles.\r\n"); return false; }
    int leg=0;
    const Limit hit=referenceLimit(ref,limits,checkMargin,leg);
    if(hit!=Limit::None) {
        char why[64], line[200];
        limitText(hit,leg,why,sizeof why);
        snprintf(line,sizeof line,"NMPC path: joint travel or model limits exceeded at t=%lu ms (%s; safety margin %ld.%ld deg"
                 " per joint).\r\n",static_cast<unsigned long>(n*10U),why,marginTenths()/10,marginTenths()%10);
        XX_write(line); return false;
    }
    if(path==Path::PickPlaceAB)
        for(int j=0;j<3;++j)
            if(fabsf(ref.x.v[j])>pickSpeedMax) {
                char line[160];
                snprintf(line,sizeof line,"NMPC path: q4 joint speed above %ld deg/s at t=%lu ms (M%d): increase T.\r\n",
                         lroundf(pickSpeedMax/rad),static_cast<unsigned long>(n*10U),motorOfLeg(j)+1);
                XX_write(line); return false;
            }
    ModelOutput held; const float zero[3]{};
    if(!model(ref.x,zero,held)) { XX_write("NMPC path: TCP unreachable on the lower CAD branch.\r\n"); return false; }
    for(int j=0;j<3;++j) {
        const float lo=ref.x.q[j]-limits.lo[j], hi=limits.hi[j]-ref.x.q[j];
        if(lo<pathLoMargin) { pathLoMargin=lo; pathLoMotor=motorOfLeg(j); }
        if(hi<pathHiMargin) { pathHiMargin=hi; pathHiMotor=motorOfLeg(j); }
        pathSpeed=fmaxf(pathSpeed,fabsf(ref.x.v[j]));
        if(fabsf(held.torque[j])>pathHold) { pathHold=fabsf(held.torque[j]); pathHoldMotor=motorOfLeg(j); }
    }
    pathTopZ=fmaxf(pathTopZ,point.p[2]);
    if(!n) memcpy(approachQ,q,sizeof approachQ);
    if(n==frames) memcpy(target,q,sizeof target);
    return true;
}

bool pathAllowed() {
    const unsigned frames=static_cast<unsigned>(lroundf(pathDuration(path,pathCycles,&pick)/dt));
    // Every q4 cycle repeats the first: one cycle and the end at rest at A cover the whole path.
    unsigned checked=frames;
    if(path==Path::PickPlaceAB) {
        const unsigned cycle=static_cast<unsigned>(lroundf(pick.period/dt));
        if(cycle<checked) checked=cycle;
    }
    pathLoMargin=pathHiMargin=1e9f; pathSpeed=0; pathTopZ=-1e9f; pathHold=0; pathHoldMotor=0;
    for(unsigned n=0;n<=checked;++n) if(!pathSampleAllowed(n,frames)) return false;
    if(checked<frames && !pathSampleAllowed(frames,frames)) return false;
    moveFrames=approachFrames+frames;
    return true;
}

// Joint speed limit of every move (limits.speed below and in XX_startNMPC, the same formula; the MATLAB test
// test_firmware_match reads it there): 337.5 deg/s at 1600 STEP/rev. For the o and / messages.
float plainSpeedLimit() { return fminf(600*rad,(maxBatchPulses-1U)*stepRad/dt); }

// Limits of a path: calibrated joint travel (motor -> CAD leg) and the STEP rate of one frame.
void setPathLimits() {
    limits.speed=fminf(600*rad,(maxBatchPulses-1U)*stepRad/dt);
    for(int i=0;i<3;++i) {
        limits.lo[cad[i]]=ArmTravel::edgeAngle[i]*(rad/100);
        limits.hi[cad[i]]=ArmTravel::lowerAngle(i)*(rad/100);
    }
}

// q4: the entered pick-place against the calibrated travel and the model limits, without STEP and
// without HOME. Prints the smallest margins on success, the first violation otherwise.
bool checkPick() {
    if(!(pickSet[0] && pickSet[1])) {
        XX_write(pickSet[0]?"q4: B missing, enter >x,y,z (CAD mm).\r\n":
                 pickSet[1]?"q4: A missing, enter <x,y,z (CAD mm).\r\n":
                            "q4: enter A (pick) with <x,y,z and B (place) with >x,y,z, CAD mm.\r\n");
        return false;
    }
    setPathLimits();
    const Path selected=path;
    path=Path::PickPlaceAB;
    const bool ok=pathAllowed();
    path=selected;
    char line[200];
    if(ok) snprintf(line,sizeof line,"q4 check OK: top z=%ld mm; smallest margin (0.1 deg) to CTHT=%ld (M%d), to the lower"
                    " limit=%ld (M%d); max joint speed=%ld deg/s (cap %ld).\r\n",lroundf(pathTopZ*1000),lroundf(pathLoMargin/rad*10),
                    pathLoMotor+1,lroundf(pathHiMargin/rad*10),pathHiMotor+1,lroundf(pathSpeed/rad),lroundf(pickSpeedMax/rad));
    else snprintf(line,sizeof line,"q4 check FAILED: change A/B, the lift or the period (=T,H); y and v refuse this path.\r\n");
    XX_write(line);
    return ok;
}

void describeMove() {
    char line[240];
    const unsigned tenths=static_cast<unsigned>(lroundf(pathDuration(path,pathCycles,&pick)*10));
    if(path==Path::Circle)
        snprintf(line,sizeof line,"Move q1: circle r=%ld mm around (%ld,%ld,%ld) mm, %ld ms/turn, %u turns, radius in/out over %ld ms;"
                 " %u.%u s after a 2 s joint approach to the centre, ends at rest at the centre.\r\n",
                 lroundf(pathRadius*1000),lroundf(pathCentre[0]*1000),lroundf(pathCentre[1]*1000),lroundf(pathCentre[2]*1000),
                 lroundf(pathPeriod*1000),pathCycles,lroundf(pathRamp*1000),tenths/10,tenths%10);
    else if(path==Path::PickPlace)
        snprintf(line,sizeof line,"Move q2: pick-place A/B=(%ld/%ld,%ld,%ld) mm, lift %ld mm, %ld ms per A-B-A, %u cycles, enters A from the centre in %ld ms;"
                 " %u.%u s after a 2 s joint approach to the centre, ends at rest at A.\r\n",
                 lroundf((pathCentre[0]-pickOffsetX)*1000),lroundf((pathCentre[0]+pickOffsetX)*1000),lroundf(pathCentre[1]*1000),
                 lroundf((pathCentre[2]+pickOffsetZ)*1000),lroundf(pickLift*1000),lroundf(pathPeriod*1000),pathCycles,
                 lroundf(pathRamp*1000),tenths/10,tenths%10);
    else if(path==Path::Draw)
        snprintf(line,sizeof line,"Move q3: draw UET %ld mm high as outlines, centred on the @ target, pen down at its z and up %ld mm"
                 " between letters; %u.%u s after a 2 s joint approach above the centre, ends there. Readable from the M1 side.\r\n",
                 lroundf(DrawPath::height*1000),lroundf(DrawPath::lift*1000),tenths/10,tenths%10);
    else if(path==Path::Calib)
        snprintf(line,sizeof line,"Move q5: calibration dots %dx%d, %ld mm apart around the @ target, pen down %ld ms on each,"
                 " up %ld mm between, rows from the top left; %u.%u s after a 2 s joint approach above the centre."
                 " Photograph on squared paper.\r\n",CalibPath::side,CalibPath::side,lroundf(CalibPath::step*1000),
                 lroundf(CalibPath::dwell*1000),lroundf(CalibPath::lift*1000),tenths/10,tenths%10);
    else if(path==Path::PickPlaceAB && pickSet[0] && pickSet[1])
        snprintf(line,sizeof line,"Move q4: pick-place A=(%ld,%ld,%ld) B=(%ld,%ld,%ld) mm, lift %ld mm above the higher point,"
                 " %ld ms per A-B-A, %u cycles; %u.%u s after a 2 s joint approach to A, ends at rest at A.\r\n",
                 lroundf(pick.a[0]*1000),lroundf(pick.a[1]*1000),lroundf(pick.a[2]*1000),
                 lroundf(pick.b[0]*1000),lroundf(pick.b[1]*1000),lroundf(pick.b[2]*1000),
                 lroundf(pick.lift*1000),lroundf(pick.period*1000),pathCycles,tenths/10,tenths%10);
    else if(path==Path::PickPlaceAB)
        snprintf(line,sizeof line,"Move q4: pick-place between A (<x,y,z) and B (>x,y,z), CAD mm; =T,H sets ms per A-B-A and"
                 " the lift in mm (now %ld ms, %ld mm); x<N> cycles.\r\n",lroundf(pick.period*1000),lroundf(pick.lift*1000));
    else
        snprintf(line,sizeof line,"Move q0: point to the @ TCP target, 2 s joint quintic.\r\n");
    XX_write(line);
    if(path==Path::Draw || path==Path::Calib) {
        const char *what=path==Path::Draw?"Text":"Grid";
        if(targetSet) snprintf(line,sizeof line,"%s centre / paper z (CAD mm) = %ld,%ld,%ld (the @ target).\r\n",what,
                               lroundf(tcpGoal[0]*1000),lroundf(tcpGoal[1]*1000),lroundf(tcpGoal[2]*1000));
        else snprintf(line,sizeof line,"No @ target: y needs @x,y,z first (%s centre, z = TCP with the pen on the paper), then q%d.\r\n",
                      path==Path::Draw?"text":"grid",path==Path::Draw?3:5);
        XX_write(line);
    }
}

// The command source, speed cap and torque cap the next y or v uses (o, /, ^).
void describeExperiment() {
    char line[240];
    const long plain=lroundf(plainSpeedLimit()/rad*10);   // 0.1 deg/s
    if(!experiment())
        snprintf(line,sizeof line,"NMPC command source: solver (default), joint speed limit %ld.%ld deg/s. Experiments: o1 replay,"
                 " o2 clamp, /<deg/s> speed cap, ^<0.01 N*m> torque cap.\r\n",plain/10,plain%10);
    else if(speedCap>0)
        snprintf(line,sizeof line,"NMPC EXPERIMENT: command source %s; joint speed cap %ld deg/s for the solver and the clamp,"
                 " the checks before and during a run keep %ld.%ld deg/s. o0 and /0 restore the default.\r\n",
                 sourceName(source),lroundf(speedCap/rad),plain/10,plain%10);
    else if(source!=Source::Solver)
        snprintf(line,sizeof line,"NMPC EXPERIMENT: command source %s, no speed cap (%ld.%ld deg/s). o0 restores the default.\r\n",
                 sourceName(source),plain/10,plain%10);
    else line[0]=0;
    if(line[0]) XX_write(line);
    if(torqueCap>0) {
        const long cap=lroundf(torqueCap*100), limit=lroundf(torqueLimitDefault()*100);   // 0.01 N*m
        snprintf(line,sizeof line,"NMPC EXPERIMENT: model torque cap %ld.%02ld N*m for the solver only (each step's acceleration"
                 " scaled to keep it); the checks before and during a run keep %ld.%02ld N*m. ^0 removes it.\r\n",
                 cap/100,cap%100,limit/100,limit%100);
        XX_write(line);
    }
}
}

// q0..q5: point, circle, pick-place, drawing, pick-place between < A and > B, calibration dots; x<N>: turns /
// cycles of a path. Takes effect on the next y or v; q4 is checked at once.
void XX_nmpcSelectPath(char key,uint32_t value) {
    if(mode!=Mode::Idle) { XX_write("NMPC busy: move unchanged.\r\n"); return; }
    if(key=='q') {
        if(value>5) {
            XX_write("q0 = point (@ target), q1 = circle, q2 = pick-place, q3 = draw UET at the @ target,"
                     " q4 = pick-place between < A and > B, q5 = calibration dots at the @ target. Move unchanged.\r\n");
            return;
        }
        path=static_cast<Path>(value);
    } else {
        if(value<1 || value>maxPathCycles) { XX_write("x1..x10: path turns / cycles. Unchanged.\r\n"); return; }
        pathCycles=value;
    }
    describeMove();
    if(key=='q' && path==Path::PickPlaceAB) checkPick();
}

// o<N>: command source, 0 = solver, 1 = replay, 2 = clamp; /<deg/s>: joint speed cap of the solver and the
// clamp, 0 = off; ^<0.01 N*m>: model torque cap of the solver, 0 = off. Takes effect on the next y or v.
void XX_nmpcExperiment(char key,uint32_t value) {
    if(mode!=Mode::Idle) { XX_write("NMPC busy: unchanged.\r\n"); return; }
    if(key=='o') {
        if(value>2) {
            XX_write("o0 = solver (default), o1 = replay the reference, o2 = reference rate-limited to the cap. Unchanged.\r\n");
            return;
        }
        source=static_cast<Source>(value);
    } else if(key=='^') {
        const long most=lroundf(torqueLimitDefault()*100);   // 0.01 N*m
        if(value && (value<10 || static_cast<long>(value)>most)) {
            char line[112];
            snprintf(line,sizeof line,"^<0.01 N*m>: model torque cap 10..%ld (0.10..%ld.%02ld N*m), ^0 = none. Unchanged.\r\n",
                     most,most/100,most%100);
            XX_write(line); return;
        }
        torqueCap=value*0.01f;
    } else {
        const uint32_t most=static_cast<uint32_t>(plainSpeedLimit()/rad);
        if(value && (value<5 || value>most)) {
            char line[96];
            snprintf(line,sizeof line,"/<deg/s>: joint speed cap 5..%lu, /0 = none. Unchanged.\r\n",static_cast<unsigned long>(most));
            XX_write(line); return;
        }
        speedCap=value*rad;
    }
    describeExperiment();
}

bool XX_nmpcBusy() { return mode!=Mode::Idle; }

void XX_nmpcGeometry(char key,const int32_t values[3]) {
    if(key=='#') mapSet=false;
    if(key=='@') targetSet=false;
    if(key=='<') pickSet[0]=false;     // a new entry replaces the point, also if it is rejected
    if(key=='>') pickSet[1]=false;
    if(!values) return;
    if(key=='<' || key=='>') {
        // q4 point: reachable on the lower branch, inside the calibrated travel, model limits at rest, all
        // with the safety margin.
        const int k=key=='>';
        const char name=k?'B':'A';
        char line[200];
        if(mode!=Mode::Idle) { XX_write("NMPC busy: point not stored.\r\n"); return; }
        float p[3], q[3];
        for(int i=0;i<3;++i) p[i]=values[i]/1000.0f;
        if(!inverse(p,q)) {
            snprintf(line,sizeof line,"q4 %c rejected: TCP unreachable on the lower CAD branch.\r\n",name);
            XX_write(line); return;
        }
        setPathLimits();
        for(int i=0;i<3;++i) {
            const int j=cad[i];
            if(q[j]-checkMargin<limits.lo[j] || q[j]+checkMargin>limits.hi[j]) {
                snprintf(line,sizeof line,"q4 %c rejected: M%d at %ld (0.01 deg), travel %ld..%ld with the %ld.%ld deg safety margin.\r\n",
                         name,i+1,lroundf(q[j]/rad*100),lroundf((limits.lo[j]+checkMargin)/rad*100),
                         lroundf((limits.hi[j]-checkMargin)/rad*100),marginTenths()/10,marginTenths()%10);
                XX_write(line); return;
            }
        }
        Ref rest{};
        memcpy(rest.x.q,q,sizeof rest.x.q);
        int leg=0;
        const Limit hit=referenceLimit(rest,limits,checkMargin,leg);
        if(hit!=Limit::None) {
            char why[64];
            limitText(hit,leg,why,sizeof why);
            snprintf(line,sizeof line,"q4 %c rejected: %s at rest (safety margin %ld.%ld deg per joint).\r\n",name,why,
                     marginTenths()/10,marginTenths()%10);
            XX_write(line); return;
        }
        const float *other=k?pick.a:pick.b;
        if(pickSet[1-k] && fabsf(p[0]-other[0])+fabsf(p[1]-other[1])+fabsf(p[2]-other[2])<0.0005f) {
            XX_write("q4: A and B must differ. Point not stored.\r\n"); return;
        }
        memcpy(k?pick.b:pick.a,p,sizeof p);
        pickSet[k]=true;
        snprintf(line,sizeof line,"q4 %c (%s) = %ld,%ld,%ld mm stored; M1/M2/M3 = %ld,%ld,%ld (0.01 deg).\r\n",name,
                 k?"place":"pick",static_cast<long>(values[0]),static_cast<long>(values[1]),static_cast<long>(values[2]),
                 lroundf(q[cad[0]]/rad*100),lroundf(q[cad[1]]/rad*100),lroundf(q[cad[2]]/rad*100));
        XX_write(line);
        checkPick();
        return;
    }
    if(key=='=') {
        // q4 timing and lift: T ms per A-B-A cycle (whole frames per half cycle), H mm above the higher point.
        if(mode!=Mode::Idle) { XX_write("NMPC busy: unchanged.\r\n"); return; }
        if(values[0]<pickPeriodMinMs || values[0]>pickPeriodMaxMs || values[1]<0 || values[1]>pickLiftMaxMm) {
            XX_write("q4 =T,H: T = 400..20000 ms per A-B-A cycle, H = 0..100 mm lift above the higher point. Unchanged.\r\n");
            return;
        }
        const int32_t periodMs=(values[0]+10)/20*20;
        pick.period=periodMs/1000.0f; pick.lift=values[1]/1000.0f;
        char line[160];
        snprintf(line,sizeof line,"q4 period %ld ms per A-B-A%s, lift %ld mm above the higher point.\r\n",
                 static_cast<long>(periodMs),periodMs!=values[0]?" (rounded to 20 ms)":"",static_cast<long>(values[1]));
        XX_write(line);
        if(pickSet[0] || pickSet[1]) checkPick();
        return;
    }
    if(key=='#') {
        unsigned mask=0;
        for(int i=0;i<3;++i) {
            if(values[i]<1 || values[i]>3) break;
            cad[i]=values[i]-1; mask|=1U<<cad[i];
        }
        mapSet=mask==7;
        XX_write(mapSet?"NMPC CAD order set.\r\n":"NMPC order must contain 1,2,3 once each.\r\n");
    } else if(key=='%') {
        if(XX_homeBusy() || XX_nmpcBusy() || (dev.motorReady && dev.motor->anyBusy())) {
            XX_write("Calibration rejected: wait for IDLE.\r\n"); return;
        }
        for(int i=0;i<3;++i) {
            if(values[i]<-2000 || values[i]>=ArmTravel::operatingMax(i)) {
                XX_write("Invalid contact angle for the operating range. Previous settings retained.\r\n"); return;
            }
        }
        // Also the nominal angle a later HOME keeps when it has no table reference (GROUP_HOME v4).
        { IrqGuard lock; memcpy(ArmTravel::edgeAngle,values,sizeof ArmTravel::edgeAngle);
          memcpy(ArmTravel::nominalEdge,values,sizeof ArmTravel::nominalEdge); }
        XX_write("Upper-edge calibration set in M1/M2/M3 order for this session.\r\n");
    } else if(key=='@') {
        for(int i=0;i<3;++i) tcpGoal[i]=values[i]*0.001f;
        float q[3];
        targetSet=inverse(tcpGoal,q);
        XX_write(targetSet?"TCP target stored; y starts after HOME and calibration.\r\n":"TCP unreachable on lower CAD branch.\r\n");
        if(targetSet && path!=Path::Point) { path=Path::Point; describeMove(); }   // a target means a point move
    }
}

void XX_startNMPC(bool live) {
    if(XX_nmpcBusy() || XX_homeBusy() || (dev.motorReady && dev.motor->anyBusy())) {
        XX_write("NMPC start rejected: motion in progress.\r\n"); return;
    }
    if(live && !mapSet) { XX_write("Invalid CAD override. Restore #3,2,1 or restart.\r\n"); return; }
    // Point, Draw and Calib use the '@' target (the goal; the text / grid centre with the paper height).
    const bool needsTarget=path==Path::Point || path==Path::Draw || path==Path::Calib;
    if(live && !((!needsTarget || targetSet) && XX_encodersAvailable(7) && dev.motorReady &&
                 !dev.motor->fault() && XX_homeReferences(edges))) {
        XX_write(path==Path::Point?"Need @ TCP, completed upper group HOME, valid switch state and encoders.\r\n":
                 path==Path::Draw?"Need @ target (text centre; z = TCP with the pen on the paper), then q3,"
                                  " completed upper group HOME, valid switch state and encoders.\r\n":
                 path==Path::Calib?"Need @ target (grid centre; z = TCP with the pen on the paper), then q5,"
                                   " completed upper group HOME, valid switch state and encoders.\r\n":
                 "Need completed upper group HOME, valid switch state and encoders.\r\n");
        return;
    }
    cyclesPerUs=SystemCoreClock/1000000U;
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t before=DWT->CYCCNT; __DSB(); __ISB();
    if(!cyclesPerUs || DWT->CYCCNT==before) { XX_write("NMPC: cycle counter unavailable.\r\n"); return; }

    // A frame carries at most maxBatchPulses STEP; keep one STEP of rounding headroom.
    limits.speed=fminf(600*rad,(maxBatchPulses-1U)*stepRad/dt);
    command=State{};
    if(path!=Path::Point) {
        if(path==Path::PickPlaceAB && !(pickSet[0] && pickSet[1])) { checkPick(); return; }   // prints what is missing
        // Calibrated joint travel in BENCH too: a BENCH path starts on the path start instead.
        for(int i=0;i<3;++i) {
            const int j=cad[i];
            if(live && !dev.motor->snapshot(i).armed) { XX_write("NMPC: all three axes must be armed.\r\n"); return; }
            limits.lo[j]=ArmTravel::edgeAngle[i]*(rad/100);
            limits.hi[j]=ArmTravel::lowerAngle(i)*(rad/100);
        }
        if(path==Path::Draw) memcpy(drawOrigin,targetSet?tcpGoal:DrawPath::defaultOrigin,sizeof drawOrigin);
        if(path==Path::Calib) memcpy(drawOrigin,targetSet?tcpGoal:CalibPath::defaultOrigin,sizeof drawOrigin);
        if(!pathAllowed()) return;
        if(!live) memcpy(command.q,approachQ,sizeof command.q);
    } else {
        if(live) {
            if(!inverse(tcpGoal,target)) { XX_write("Invalid TCP.\r\n"); return; }
            for(int i=0;i<3;++i) {
                const int j=cad[i];
                if(!dev.motor->snapshot(i).armed) { XX_write("NMPC: all three axes must be armed.\r\n"); return; }
                limits.lo[j]=ArmTravel::edgeAngle[i]*(rad/100);
                limits.hi[j]=ArmTravel::lowerAngle(i)*(rad/100);
                if(target[j]<limits.lo[j] || target[j]>limits.hi[j]) { XX_write("TCP exceeds joint travel.\r\n"); return; }
            }
        } else {
            for(int j=0;j<3;++j) {
                command.q[j]=30*rad; limits.lo[j]=-20*rad; limits.hi[j]=80*rad;
            }
            target[0]=34*rad; target[1]=27*rad; target[2]=32*rad;
        }
        memcpy(approachQ,target,sizeof approachQ);
        moveFrames=approachFrames;
    }
    {
        // The end pose at rest (a point target or the end of a path) keeps the safety margin too.
        Ref goal{}; memcpy(goal.x.q,target,sizeof goal.x.q);
        int leg=0;
        const Limit hit=referenceLimit(goal,limits,checkMargin,leg);
        if(hit!=Limit::None) {
            char why[64], line[160];
            limitText(hit,leg,why,sizeof why);
            snprintf(line,sizeof line,"NMPC: target fails the limits (%s; safety margin %ld.%ld deg per joint).\r\n",why,
                     marginTenths()/10,marginTenths()%10);
            XX_write(line); return;
        }
        // Torque cap (NMPC_CMD v14): scaling the acceleration cannot remove the torque that holds the move
        // (gravity and speed terms; the path at its speed, a point target at rest). A cap without torqueHoldRoom
        // above it would leave nothing to follow or stop with: refuse the run now rather than stop mid-move.
        if(torqueCap>0 && source==Source::Solver) {
            float hold=pathHold; int motor=pathHoldMotor;
            if(path==Path::Point) {
                ModelOutput held; const float zero[3]{};
                hold=0; motor=0;
                if(model(goal.x,zero,held))
                    for(int j=0;j<3;++j) if(fabsf(held.torque[j])>hold) { hold=fabsf(held.torque[j]); motor=motorOfLeg(j); }
            }
            if(hold>torqueCap-torqueHoldRoom) {
                const long cap=lroundf(torqueCap*100), need=lroundf(hold*100), room=lroundf(torqueHoldRoom*100);
                char line[200];
                snprintf(line,sizeof line,"NMPC: torque cap %ld.%02ld N*m too low: holding this move takes %ld.%02ld N*m (M%d), the"
                         " solver needs %ld.%02ld N*m more to accelerate. Raise ^ or ^0.\r\n",cap/100,cap%100,need/100,need%100,
                         motor+1,room/100,room%100);
                XX_write(line); return;
            }
        }
    }
    solver.reset();
    memset(issued,0,sizeof issued); memset(trim,0,sizeof trim); memset(trimApplied,0,sizeof trimApplied);
    restFrames=0;
    memset(maxFollowing,0,sizeof maxFollowing);
    memset(startedIssued,0,sizeof startedIssued);
    for(auto &f:frameIssued) f=0;
    queued=false; queuedMask=0;
    sample=dwell=reduced=brakes=solverLate=cycleLate=faultSolve=0; budgetStops=maxEvaluations=0;
    solveTime=Timing{}; cycleTime=Timing{};
    // Experiment settings of this run: the speed cap reaches the solver and the clamp only, the torque cap the
    // solver only (the clamp has no acceleration to scale, the replay ignores every cap).
    solveLimits=limits;
    if(speedCap>0) solveLimits.speed=fminf(limits.speed,speedCap);
    solveLimits.torque=torqueCap;
    runSource=source; runCap=speedCap; runTorqueCap=torqueCap; runExperiment=experiment(); runPath=path;
    maxCommandSpeed=maxReferenceLag=maxSpeedChange=maxTcpDeviation=0; speedMotor=lagMotor=0;
    capFrames=replayFrames=clampFrames=0; tcpMeasured=false;
    maxTorque=0; torqueMotor=0; torqueFrames=scaledFrames=0; torqueMeasured=false;
    logCount=0; logTruncated=false;
    XX_write(live?"NMPC LIVE, ! stops. Other keys are ignored until the report.\r\n":
             "NMPC BENCH: synthetic feedback, no STEP, the robot stays still. Keys are ignored until the report;"
             " then y runs the move.\r\n");
    if(runExperiment) describeExperiment();
    IrqGuard lock;
    if(dev.commandEpoch!=dev.stopEpoch) return;
    lastLive=live; epoch=dev.stopEpoch; missedSlots=0; pending=computing=false; divider=0;
    XX_dropQueuedCommands(); outcome="running"; mode=live?Mode::Live:Mode::Bench;
}

void XX_nmpcTickISR(const int32_t counts[3],uint32_t sampleCycles) {
    if(mode!=Mode::Bench && mode!=Mode::Live) return;
    if(dev.stopEpoch!=epoch) { finish("STOP / encoder or UART fault",true); return; }
    if(mode==Mode::Live && (!counts || !XX_homeReferences(nullptr) || dev.motor->fault())) {
        finish("HOME / limit / timer fault",true); return;
    }
    if(mode==Mode::Live) for(int i=0;i<3;++i) {
        const int64_t down=static_cast<int64_t>(edges[i])-counts[i];
        if(!ArmTravel::within(i,down)) { finish("measured joint travel exceeded",true); return; }
    }
    if(++divider<10) return;
    divider=0;
    IrqGuard lock;
    if(pending || computing) {
        ++missedSlots;
        if(mode==Mode::Live) finish("missed 10 ms frame",true);
        return;
    }
    if(mode==Mode::Live && dev.motor->anyBusy()) { finish("previous pulse batch overran",true); return; }
    // Every batch started before this tick has completed: that is the STEP count behind
    // this encoder sample. Then start the batch queued during the last frame.
    for(int i=0;i<3;++i) frameIssued[i]=startedIssued[i];
    if(mode==Mode::Live && queued) {
        queued=false;
        if(!XX_startWorkSteps(queuedMask,queuedJobs)) { finish("STEP commit rejected",true); return; }
        memcpy(startedIssued,queuedIssued,sizeof startedIssued);
    }
    for(int i=0;i<3;++i) frameCounts[i]=counts?counts[i]:0;
    stamp=sampleCycles; pending=true;
}

void XX_serviceNMPC() {
    if(mode==Mode::Report) {
        XX_reportNMPC();
        IrqGuard lock; mode=Mode::Idle; return;
    }
    uint32_t t0;
    int32_t count[3], completed[3];  // encoder sample and the STEP completed before it
    {
        IrqGuard lock;
        if(!pending) return;
        pending=false; computing=true; t0=stamp;
        for(int i=0;i<3;++i) { count[i]=frameCounts[i]; completed[i]=frameIssued[i]; }
    }
    // x: measured angles (encoder) with the commanded velocity; used only to supervise
    // travel/constraints and to confirm arrival. The CZ880 closes the position loop on
    // the issued STEP count, so feeding its lag back into the plan made a second, delayed
    // position loop that oscillated on the robot (26/11/2026: DIR reversals, pulse bursts).
    State x=command;
    int64_t following[3]{};  // origin - encoder - issued STEP, 1/cntDen CNT: < 0 = arm short of the command
    if(lastLive) for(int i=0;i<3;++i) {
        const int j=cad[i];
        if(!sample) origin[i]=count[i];
        const int64_t down=static_cast<int64_t>(edges[i])-count[i];
        // Compare with the STEP already emitted; the batch started at this tick is still running.
        following[i]=(static_cast<int64_t>(origin[i])-count[i])*cntDen-static_cast<int64_t>(completed[i])*cntNum;
        const int64_t size=following[i]<0?-following[i]:following[i];
        if(size>maxFollowing[i]) maxFollowing[i]=size;
        if(size>HOME_FOLLOW_ERROR_COUNTS*cntDen) {
            finish("encoder following / travel bound",true); return;
        }
        x.q[j]=ArmTravel::edgeAngle[i]*(rad/100)+down*countRad;
        if(!sample) { command.q[j]=previousQ[j]=x.q[j]; encoderSpeed[j]=0; }
        encoderSpeed[j]+=(dt/(0.02f+dt))*((x.q[j]-previousQ[j])/dt-encoderSpeed[j]);
        previousQ[j]=x.q[j];
    }
    if(!sample) memcpy(startQ,x.q,sizeof startQ);
    // Plan from the command state (feedforward to the closed-loop driver). The following
    // error above stays bounded by HOME_FOLLOW_ERROR_COUNTS; it is not fed back.
    const State prediction=command;
    // The window moves one sample per frame: keep the nodes of the last frame and add the new last
    // one (a path node costs an IK with exact rates, see DeltaNMPC::jointReference).
    bool referenced=true;
    if(!sample) {
        for(int k=0;k<=horizon && referenced;++k) referenced=moveReference(referenceLeadFrames+k,refs[k]);
    } else {
        memmove(refs,refs+1,horizon*sizeof refs[0]);
        referenced=moveReference(sample+referenceLeadFrames+horizon,refs[horizon]);
    }
    if(!referenced) { recordCycle(elapsedUs(t0)); finish("path reference unreachable",true); return; }
    const uint32_t begin=DWT->CYCCNT;
    const Budget budget{cycleCounter,begin,solverBudgetUs*cyclesPerUs};
    // The frame's command starts at from (the command state; the clamp's slope as its velocity) with the
    // constant acceleration a: the solver's first move (default), the reference's own (replay), or none
    // (clamp: the reference rate-limited per joint, linear inside the frame).
    State from=command;
    float a[3]{};
    Result result=Result::Tracking;
    if(runSource==Source::Solver) result=solver.solve(prediction,refs,solveLimits,a,&budget);
    else if(runSource==Source::Replay) memcpy(a,refs[0].a,sizeof a);
    else for(int j=0;j<3;++j) {
        const float reach=solveLimits.speed*dt;
        from.v[j]=fminf(fmaxf(refs[1].x.q[j]-command.q[j],-reach),reach)/dt;
    }
    const uint32_t solveUs=elapsedUs(begin);
    const SolveStats stats=runSource==Source::Solver?solver.stats():SolveStats{};
    solveTime.add(solveUs); solverLate+=solveUs>solverHardLimitUs;
    budgetStops+=stats.timedOut;
    if(stats.evaluations>maxEvaluations) maxEvaluations=stats.evaluations;
    if(result==Result::Infeasible || (lastLive && solveUs>solverHardLimitUs)) {
        if(lastLive && result==Result::Infeasible) {
            faultSolve=sample+1;
            for(int i=0;i<3;++i) {
                const int j=cad[i];
                faultAxes[i]={count[i],static_cast<int32_t>(origin[i]-ArmTravel::stepsToCounts(completed[i])),
                    (prediction.q[j]-limits.lo[j])/countRad,prediction.v[j]/rad};
            }
        }
        recordCycle(elapsedUs(t0));
        // With a torque cap (v14) a plan that cannot be checked is most likely the cap's: in SIL, q4 at 0.8 s
        // stops at the first path frame, at rest, with a cap of 0.80 N*m and runs with 0.85.
        const char *why=result!=Result::Infeasible?"solver over 8 ms":
            stats.timedOut?(runTorqueCap>0?"solver time budget, no checked plan (torque cap set: try a higher ^ or ^0)":
                                           "solver time budget, no checked plan"):
            runTorqueCap>0?"infeasible horizon (torque cap set: try a higher ^ or ^0)":"infeasible horizon";
        finish(why,true);
        return;
    }
    reduced+=result==Result::Reduced; brakes+=result==Result::Braking;
    replayFrames+=runSource==Source::Replay; clampFrames+=runSource==Source::Clamp;
    memcpy(x.v,from.v,sizeof x.v);   // the commanded velocity (the clamp's slope)
    if(lastLive && !intervalAllowed(x,a,limits)) {
        recordCycle(elapsedUs(t0)); finish("measured trajectory violates bounds",true); return;
    }
    State next=runSource==Source::Replay?refs[1].x:advance(from,a,dt);
    bool settled=sample>=moveFrames;
    bool hold=false;   // settled: the batch replays a held position, not the command
    // Once in the TCP tolerance at crawl speed, keep the last quantised position.
    // Repeatedly chasing a fraction of one STEP otherwise prevents velocity settling.
    for(int j=0;j<3;++j) settled&=fabsf(command.v[j])*dt<=stepRad;   // x.v is the command velocity
    if(settled) {
        ModelOutput m,g;
        State goal{}; memcpy(goal.q,target,sizeof goal.q);
        const float zero[3]{};
        settled=model(x,zero,m) && model(goal,zero,g);
        if(settled) {
            float d2=0;
            for(int j=0;j<3;++j) { const float d=m.tcp[j]-g.tcp[j]; d2+=d*d; }
            settled=d2<=0.0005f*0.0005f;
        }
    }
    const bool tcpInside=settled;   // TCP from the encoders within tolerance, command at crawl speed
    if(settled && lastLive) {
        hold=true;
        for(int i=0;i<3;++i) {
            next.q[cad[i]]=startQ[cad[i]]+(issued[i]-trimApplied[i])*stepRad;
            next.v[cad[i]]=0;
        }
    } else if(lastLive && !intervalAllowed(from,a,limits)) {
        recordCycle(elapsedUs(t0)); finish("command trajectory violates bounds",true); return;
    }
    for(int j=0;j<3;++j) settled&=fabsf(lastLive?encoderSpeed[j]:x.v[j])<=0.5f*rad;
    dwell=settled?dwell+1:0;
    // At-rest STEP trim. Without feedback in the plan, a static offset between the issued STEP
    // and the encoder stays: e.g. an arm held up to HOME_HELD_UP_TOLERANCE_COUNTS above its
    // switch edge, which the HOME tick projects onto the edge. Correct it only once the reference
    // has ended and every encoder has stood still (+-trimStillCounts) for trimWaitFrames: the
    // closed-loop driver keeps creeping or overshooting for a while after the command stops, and
    // trims taken then were wrong on the robot (28/11/2026: rest counts matched the target where
    // no trim was applied; a trim of -4 STEP left M1 7.7 CNT off). The whole static offset is then
    // corrected at once. Offsets below trimMinCounts stay while the TCP is inside its tolerance.
    // Outside it, offsets of trimMinCounts or more are corrected first: a driver still creeping
    // after the window keeps up to ~4 CNT that fade later, and the 1 STEP threshold applied to all
    // axes beside a held HOME offset trimmed such an axis (nmpc_lag_test, M2 left 5 CNT off once
    // HOME started from 14 deg on every arm, 30/11/2026). Only when no large offset is left and the
    // TCP is still outside, the next window corrects offsets down to 1 STEP.
    if(lastLive) {
        bool rest=sample>=moveFrames;
        for(int j=0;j<3;++j) rest&=fabsf(command.v[j])*dt<=stepRad;
        for(int i=0;i<3;++i) rest&=trimApplied[i]==trim[i];   // no correction still ramping in
        bool still=rest && restFrames>0;
        for(int i=0;i<3 && still;++i) still=count[i]-stillRef[i]<=trimStillCounts && stillRef[i]-count[i]<=trimStillCounts;
        if(still) ++restFrames;
        else { restFrames=rest?1:0; memcpy(stillRef,count,sizeof stillRef); }
        if(restFrames>trimWaitFrames) {
            bool stepped=false, large=false;
            // Measured minus planned travel (1/cntDen CNT): the trim already issued is part of
            // the plan offset, so it must not be counted as error again. < 0 = arm short of the plan.
            int64_t planError[3];
            for(int i=0;i<3;++i) {
                planError[i]=following[i]+static_cast<int64_t>(trim[i])*cntNum;
                large|=planError[i]<=-trimMinCounts*cntDen || planError[i]>=trimMinCounts*cntDen;
            }
            const int64_t threshold=(tcpInside || large)?trimMinCounts*cntDen:cntNum;   // 1/cntDen CNT
            for(int i=0;i<3;++i) {
                if(planError[i]>-threshold && planError[i]<threshold) continue;
                const int64_t shortBy=-planError[i];   // nearest whole STEP of the static offset
                const int32_t correction=static_cast<int32_t>((shortBy>=0?shortBy+cntNum/2:shortBy-cntNum/2)/cntNum);
                if(!correction) continue;
                if(trim[i]+correction>trimMaxSteps || trim[i]+correction<-trimMaxSteps) {
                    recordCycle(elapsedUs(t0)); finish("static offset beyond HOME tolerance",true); return;
                }
                trim[i]+=correction; stepped=true;
            }
            if(stepped) { restFrames=0; dwell=0; }
        }
        // A decided correction enters the command one STEP per frame (2.25 deg/s at 1600 STEP/rev),
        // not as a burst of edges at the minimum spacing; ARRIVED waits until it is complete.
        for(int i=0;i<3;++i) if(trimApplied[i]!=trim[i]) {
            trimApplied[i]+=trim[i]>trimApplied[i]?1:-1; dwell=0;
        }
    }
    StepJob jobs[3]{}; int32_t nextIssued[3]{}; uint8_t mask=0;
    if(lastLive && !buildJobs(from,a,next,hold,jobs,nextIssued,mask)) {
        recordCycle(elapsedUs(t0)); finish("pulse rate / travel bound",true); return;
    }
    // The command against the reference at the node it reaches, and this frame's log record (stored
    // at the commit).
    FrameRecord record{};
    record.solveUs=saturateU16(solveUs);
    record.kind=static_cast<uint8_t>(runSource==Source::Replay?3:runSource==Source::Clamp?4:
                                     result==Result::Reduced?1:result==Result::Braking?2:0);
    record.flags=static_cast<uint8_t>((hold?1:0)|(stats.timedOut?2:0)|(stats.torqueScaled?4:0));
    scaledFrames+=stats.torqueScaled;
    record.candidates=stats.candidates;
    record.evaluations=static_cast<uint8_t>(stats.evaluations>255?255:stats.evaluations);
    bool aboveLimit=false;
    for(int i=0;i<3;++i) {
        const int j=cad[i];
        const float speed=fmaxf(fabsf(from.v[j]),fabsf(next.v[j]));   // linear inside the frame
        if(speed>maxCommandSpeed) { maxCommandSpeed=speed; speedMotor=i; }
        aboveLimit|=speed>solveLimits.speed+0.01f*rad;
        const float lag=fabsf(next.q[j]-refs[1].x.q[j]);
        if(lag>maxReferenceLag) { maxReferenceLag=lag; lagMotor=i; }
        maxSpeedChange=fmaxf(maxSpeedChange,fabsf(next.v[j]-command.v[j]));
        record.steps[i]=saturate16(static_cast<int64_t>(completed[i]));
        record.down[i]=lastLive?saturate16(static_cast<int64_t>(origin[i])-count[i]):0;
        record.cmd[i]=saturate16((next.q[j]-startQ[j])/stepRad*8);
        record.ref[i]=saturate16((refs[1].x.q[j]-startQ[j])/stepRad*8);
    }
    capFrames+=aboveLimit;
    if(runExperiment) {
        ModelOutput m,g,f; const float zero[3]{};
        if(model(next,zero,m) && model(refs[1].x,zero,g)) {
            float d2=0;
            for(int k=0;k<3;++k) d2+=(m.tcp[k]-g.tcp[k])*(m.tcp[k]-g.tcp[k]);
            maxTcpDeviation=fmaxf(maxTcpDeviation,sqrtf(d2)); tcpMeasured=true;
        }
        // Model torque at the start of the frame's command, the sample the torque cap holds (v14).
        if(model(from,a,f)) {
            bool above=false;
            for(int i=0;i<3;++i) {
                const float t=fabsf(f.torque[cad[i]]);
                if(t>maxTorque) { maxTorque=t; torqueMotor=i; }
                above|=runTorqueCap>0 && t>runTorqueCap+0.001f;
            }
            torqueFrames+=above; torqueMeasured=true;
        }
    }
    frameFrom=from;
    // Queue only in the frame that produced the sample, after the last possible STOP.
    IrqGuard lock;
    if((mode!=Mode::Live && mode!=Mode::Bench) || dev.stopEpoch!=epoch) {
        recordCycle(elapsedUs(t0)); finish("STOP before commit",true); return;
    }
    const bool arrived=dwell>=20, timeout=sample>=moveFrames+settleFrames;
    if(lastLive && (elapsedUs(t0)>=10000U || !XX_homeReferences(nullptr))) {
        recordCycle(elapsedUs(t0)); finish("deadline / limit before commit",true); return;
    }
    if(lastLive && !arrived && !timeout && mask) {
        // Queue for the next frame tick, which starts it with HOME/CTHT checks (XX_startWorkSteps).
        memcpy(queuedJobs,jobs,sizeof queuedJobs); memcpy(queuedIssued,nextIssued,sizeof queuedIssued);
        queuedMask=mask; queued=true;
    }
    const uint32_t latency=elapsedUs(t0); recordCycle(latency);
    if(lastLive && latency>=10000) { finish("command update over 10 ms",true); return; }
    command=next; memcpy(issued,nextIssued,sizeof issued);
    record.updateUs=saturateU16(latency);
    if(logCount<logCapacity) frameLog[logCount++]=record; else logTruncated=true;
    ++sample; computing=false;
    if(arrived || timeout) finish(arrived?"ARRIVED":"settle timeout",!arrived);
}

void XX_reportNMPC() {
    char line[224];
    snprintf(line,sizeof line,"NMPC %s: %s. updates=%u reduced=%u brake=%u missed_slots=%lu solver_over8ms=%u cycle_over10ms=%u\r\n",
        lastLive?"LIVE":"BENCH",outcome,sample,reduced,brakes,(unsigned long)missedSlots,solverLate,cycleLate);
    XX_write(line);
    snprintf(line,sizeof line,"DWT us mean/max: solve=%lu/%lu sample_to_update=%lu/%lu solve_calls=%lu. order=%u angles=1 target=%u\r\n",
        (unsigned long)solveTime.mean(),(unsigned long)solveTime.max,(unsigned long)cycleTime.mean(),
        (unsigned long)cycleTime.max,(unsigned long)solveTime.n,mapSet,targetSet);
    XX_write(line);
    snprintf(line,sizeof line,"Solver budget %lu us: max %u model evaluations per solve (41 = one plan, 201 = all five), budget_stops=%u\r\n",
        (unsigned long)solverBudgetUs,maxEvaluations,budgetStops);
    XX_write(line);
    // NMPC_CMD v13: where the commands came from and how they compare with the reference (G1/G2).
    snprintf(line,sizeof line,"Command source=%s, speed limit of the %s=%ld (0.1 deg/s)%s; replay/clamp frames=%u/%u;"
        " max joint speed=%ld (0.1 deg/s, M%d), frames above the limit=%u\r\n",
        sourceName(runSource),runSource==Source::Clamp?"clamp":"solver",lroundf(solveLimits.speed/rad*10),
        runCap>0?" (experimental cap; the checks keep the plain limit)":"",replayFrames,clampFrames,
        lroundf(maxCommandSpeed/rad*10),speedMotor+1,capFrames);
    XX_write(line);
    char tcp[48]="";
    if(tcpMeasured) snprintf(tcp,sizeof tcp,", max TCP distance=%ld um",lroundf(maxTcpDeviation*1e6f));
    snprintf(line,sizeof line,"Command vs reference: max |command-reference|=%ld (0.01 deg, M%d), max speed change in a frame=%ld"
        " (0.1 deg/s)%s. Frame log: %u of %u frames%s (* prints CSV)\r\n",lroundf(maxReferenceLag/rad*100),lagMotor+1,
        lroundf(maxSpeedChange/rad*10),tcp,logCount,logCapacity,logTruncated?", truncated":"");
    XX_write(line);
    // NMPC_CMD v14: model torque of the command (experiment runs) against the torque cap of the solver (G2).
    if(torqueMeasured) {
        char cap[96]="";
        const long limit=lroundf(torqueLimitDefault()*100);
        if(runTorqueCap>0)
            snprintf(cap,sizeof cap,"; torque cap of the solver=%ld (0.01 N*m, the checks keep %ld)",lroundf(runTorqueCap*100),limit);
        snprintf(line,sizeof line,"Model torque at the frame starts: max=%ld (0.01 N*m, M%d)%s; frames above the cap=%u,"
            " frames the cap scaled=%u\r\n",lroundf(maxTorque*100),torqueMotor+1,cap,torqueFrames,scaledFrames);
        XX_write(line);
    }
    if(mapSet) {
        snprintf(line,sizeof line,"M1/M2/M3 CAD legs=%d,%d,%d\r\n",cad[0]+1,cad[1]+1,cad[2]+1);
        XX_write(line);
    }
    if(lastLive) {
        snprintf(line,sizeof line,"At-rest STEP trim M1/M2/M3=%ld,%ld,%ld (max %ld; static encoder offset corrected)\r\n",
            (long)trim[0],(long)trim[1],(long)trim[2],(long)trimMaxSteps);
        XX_write(line);
        // Driver lag behind the issued STEP (compare SW6 or driver settings with the same move).
        snprintf(line,sizeof line,"Max following error M1/M2/M3 (0.1 CNT)=%ld,%ld,%ld (limit %ld CNT)\r\n",
            (long)((maxFollowing[0]*10+cntDen/2)/cntDen),(long)((maxFollowing[1]*10+cntDen/2)/cntDen),
            (long)((maxFollowing[2]*10+cntDen/2)/cntDen),(long)HOME_FOLLOW_ERROR_COUNTS);
        XX_write(line);
    }
    snprintf(line,sizeof line,"STEP %u/rev = %ld/%ld CNT per STEP, max %u Hz, <= %lu STEP per frame at the command's crossing times\r\n",
        (unsigned)MOTOR_STEPS_PER_REV,(long)cntNum,(long)cntDen,(unsigned)MOTOR_MAX_HZ,(unsigned long)maxBatchPulses);
    XX_write(line);
    if(faultSolve) for(int i=0;i<3;++i) {
        const auto &f=faultAxes[i];
        snprintf(line,sizeof line,"NMPC SNAP solve=%u M%d work_CNT=%ld expected_CNT=%ld predicted_margin_centiCNT=%ld v_centiDeg_s=%ld\r\n",
            faultSolve,i+1,(long)f.workCnt,(long)f.expectedCnt,lroundf(100*f.marginCounts),lroundf(100*f.velocityDegS));
        XX_write(line);
    }
    snprintf(line,sizeof line,"M1/M2/M3 upper CTHT angles (0.01 deg)=%ld,%ld,%ld; effective down limits=%ld,%ld,%ld\r\n",
        (long)ArmTravel::edgeAngle[0],(long)ArmTravel::edgeAngle[1],(long)ArmTravel::edgeAngle[2],
        (long)ArmTravel::lowerAngle(0),(long)ArmTravel::lowerAngle(1),(long)ArmTravel::lowerAngle(2));
    XX_write(line);
    snprintf(line,sizeof line,"Operating ceiling M1/M2/M3 (0.01 deg)=%ld,%ld,%ld; table contact=%ld,%ld,%ld\r\n",
        (long)ArmTravel::operatingMax(0),(long)ArmTravel::operatingMax(1),(long)ArmTravel::operatingMax(2),
        (long)ArmTravel::tableContact(0),(long)ArmTravel::tableContact(1),(long)ArmTravel::tableContact(2));
    XX_write(line);
    if(targetSet) {
        snprintf(line,sizeof line,"TCP goal (CAD mm)=%ld,%ld,%ld\r\n",lroundf(tcpGoal[0]*1000),
            lroundf(tcpGoal[1]*1000),lroundf(tcpGoal[2]*1000));
        XX_write(line);
    }
    describeMove();
}

// *: the frame log of the last y or v run as CSV between "LOG begin" and "LOG end" (capture it with the
// PuTTY session log; tools/nmpc_frame_log.py reads it). Blocking output at 115200 baud, ~6 ms per frame,
// only while everything is idle; ! aborts it.
void XX_dumpNMPCLog() {
    if(XX_nmpcBusy() || XX_homeBusy() || (dev.motorReady && dev.motor->anyBusy())) {
        XX_write("Frame log: wait for IDLE.\r\n"); return;
    }
    if(!logCount) { XX_write("Frame log empty: run y or v first.\r\n"); return; }
    const uint32_t stopEpoch=dev.stopEpoch;
    char line[224];
    char torqueText[40]="";
    if(runTorqueCap>0) snprintf(torqueText,sizeof torqueText,", torque cap %ld (0.01 N*m)",lroundf(runTorqueCap*100));
    snprintf(line,sizeof line,"LOG begin NMPC_CMD v14 frame log: %s q%d, source %s, speed limit %ld (0.1 deg/s)%s%s, %s after %u"
        " frames, %u logged%s.\r\n",lastLive?"LIVE":"BENCH",static_cast<int>(runPath),sourceName(runSource),
        lroundf(solveLimits.speed/rad*10),runCap>0?" (cap)":"",torqueText,outcome,sample,logCount,logTruncated?" (truncated)":"");
    XX_write(line);
    snprintf(line,sizeof line,"LOG meta live=%d path=%d source=%d cap_cdeg_s=%ld limit_cdeg_s=%ld torque_cap_cNm=%ld step_udeg=%ld"
        " cnt_num=%ld cnt_den=%ld dt_ms=10 start_cdeg=%ld,%ld,%ld frames=%u logged=%u truncated=%d\r\n",lastLive?1:0,
        static_cast<int>(runPath),static_cast<int>(runSource),lroundf(runCap/rad*100),lroundf(solveLimits.speed/rad*100),
        lroundf(runTorqueCap*100),lroundf(stepRad/rad*1e6f),static_cast<long>(cntNum),static_cast<long>(cntDen),
        lroundf(startQ[cad[0]]/rad*100),lroundf(startQ[cad[1]]/rad*100),lroundf(startQ[cad[2]]/rad*100),sample,logCount,
        logTruncated?1:0);
    XX_write(line);
    XX_write("LOG columns: k, solve_us, update_us, kind (0 tracking, 1 reduced, 2 braking, 3 replay, 4 clamp), flags (1 held,"
             " 2 budget stop, 4 torque cap scaled), cand, evals, STEP completed at the sample M1..M3, CNT down since the first"
             " sample M1..M3, command and reference after the frame M1..M3 (1/8 STEP from the start); + = down.\r\n");
    XX_write("k,solve_us,update_us,kind,flags,cand,evals,step1,step2,step3,down1,down2,down3,cmd1,cmd2,cmd3,ref1,ref2,ref3\r\n");
    for(unsigned k=0;k<logCount;++k) {
        if(dev.stopEpoch!=stopEpoch) { XX_write("LOG aborted by STOP.\r\n"); return; }
        const FrameRecord &r=frameLog[k];
        snprintf(line,sizeof line,"%u,%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",k,
            static_cast<unsigned>(r.solveUs),static_cast<unsigned>(r.updateUs),static_cast<unsigned>(r.kind),
            static_cast<unsigned>(r.flags),static_cast<unsigned>(r.candidates),static_cast<unsigned>(r.evaluations),
            r.steps[0],r.steps[1],r.steps[2],r.down[0],r.down[1],r.down[2],r.cmd[0],r.cmd[1],r.cmd[2],r.ref[0],r.ref[1],r.ref[2]);
        XX_write(line);
    }
    XX_write("LOG end\r\n");
}
