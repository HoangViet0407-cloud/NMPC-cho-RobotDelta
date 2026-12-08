#pragma once
#include <cstdint>
#include "DrawPath.h"
#include "CalibPath.h"

// CAD order, metres, radians, radians/s and radians/s^2. No HAL or heap.
namespace DeltaNMPC {
constexpr int horizon = 20;
constexpr float dt = 0.01f;
constexpr float rad = 0.01745329252f;
struct State { float q[3]{}, v[3]{}; };
struct Ref { State x; float a[3]{}; };
// torque: cap on the model joint torque [N*m] below the motor limit (Nmpc.tau_max = 8.18 N*m), 0 = none
// (NMPC_CMD v14, G2 of the thesis review). With a cap every check uses it, and Solver::solve scales each
// candidate's acceleration so that the torque at the start of every step stays within it, with gains from a
// 10x acceleration weight (the plain gains overshoot once the cap scales their steps).
struct Limits { float lo[3], hi[3], speed; float torque=0; };
float torqueLimitDefault();   // the motor limit [N*m] every check uses without a cap
struct ModelOutput { float tcp[3], torque[3], tilt2[3], gammaCos[3]; };
bool model(const State &x, const float a[3], ModelOutput &out);
bool inverse(const float tcp[3], float q[3]);
bool intervalAllowed(const State &x,const float a[3],const Limits &limits);
State advance(const State &x, const float a[3], float seconds);
void reference(const float start[3], const float target[3], unsigned sample, Ref &ref);

// TCP paths of the simulation (lib/RobotDelta_Traj.m, Traj.mode 1 and 2 with finite Traj.cycles).
// Circle: Traj.radius around Traj.centre, one turn per Traj.period, radius ramped in over Traj.t_ramp
// and, after the last turn, back to the centre over Traj.t_ramp. PickPlace: from the centre to A in
// Traj.t_ramp, then A -> B -> A per Traj.period with Traj.lift, ending at rest at A. Since NMPC_CMD v9
// (01/12/2026) the centre and A/B are at z = -420 mm, the height of the q3 drawing (v7/v8: Traj.home,
// z = -431.35 mm, A/B 20 mm lower).
// Shape from params/RobotDelta_Params.m (Traj), checked by experiments/tests/test_firmware_match.m.
// Draw (q3, Traj.mode 5): the text outlines of DrawPath.h (generated from Draw by
// tools/export_draw_path.m) around an origin, the @ target: z = TCP height with the pen on the paper.
// PickPlaceAB (q4, NMPC_CMD v10, Traj.mode 6): pick-place between two entered points A and B, whose z
// may differ. It starts at A (no entry from the centre), each cycle A -> B -> A takes period, and ends
// at rest at A. Both pick-place paths use the same half cycle: cycloid progress along B - A and a lift
// bump 64 s^3 (1-s)^3 of amplitude lift + |zB - zA|/2, so the top is about lift above the higher
// point; with A and B level (q2) the amplitude is lift.
// Calib (q5, NMPC_CMD v11, Traj.mode 7): calibration dots of CalibPath.h (generated from Calib by
// tools/export_draw_path.m) around an origin, the @ target, evaluated like the Draw table.
constexpr float pathCentre[3] = {0, 0, -0.42f};                               // Traj.centre [m]
constexpr float pathRadius = 0.06f, pathPeriod = 2.0f, pathRamp = 1.0f;        // [m], [s], [s]
constexpr float pickOffsetX = 0.06f, pickOffsetZ = 0.0f, pickLift = 0.04f;   // A/B = centre -/+ x, + z [m]
enum class Path : uint8_t { Point = 0, Circle = 1, PickPlace = 2, Draw = 3, PickPlaceAB = 4, Calib = 5 };
struct PickPlace { float a[3], b[3], lift, period; };                         // m, m, m, s per A-B-A
// q4 before any entry: the q2 points, lift and period.
constexpr PickPlace pickDefault{{pathCentre[0]-pickOffsetX, pathCentre[1], pathCentre[2]+pickOffsetZ},
                                {pathCentre[0]+pickOffsetX, pathCentre[1], pathCentre[2]+pickOffsetZ}, pickLift, pathPeriod};
struct PathPoint { float p[3], v[3], a[3]; };                                  // m, m/s, m/s^2
// 0 for Point. pick: PickPlaceAB only (nullptr = pickDefault).
float pathDuration(Path path, unsigned cycles, const PickPlace *pick=nullptr);
// t clamped to the path. origin: Draw and Calib only (nullptr = their defaultOrigin); cycles: Circle and the
// pick-place paths; pick: PickPlaceAB only (nullptr = pickDefault).
void pathPoint(Path path, unsigned cycles, float t, PathPoint &out, const float *origin=nullptr,
               const PickPlace *pick=nullptr);
// Joint reference (CAD order, lower branch as inverse()) of a TCP point with its exact joint
// velocity and acceleration. No FK check: validate a path once with inverse() before a run.
bool jointReference(const PathPoint &point, Ref &ref);
// Reference within the acceleration limit and, followed for one sample, within the model limits.
bool referenceAllowed(const Ref &ref, const Limits &limits);
// The limit a reference fails in referenceLimit: Upper = closer than the margin to the CTHT angle (lo),
// Lower = to the lower limit (hi); Model = no FK solution (also with a joint shifted by the margin).
enum class Limit : uint8_t { None, Acceleration, Upper, Lower, Speed, Tilt, Link, Torque, Model };
// Check before a move (NMPC_CMD v12): referenceAllowed with every joint off its reference by up to margin
// [rad] either way (encoder following error, at-rest offset). The joint travel keeps the margin over the
// whole frame; the ball-joint tilt, link angle and torque keep it at the sample as the first-order worst
// case over that box, f + sum_j |f(q + margin e_j) - f(q)|, with no torque slack (the next sample covers
// the frame end). margin = 0 is referenceAllowed without its torque slack. leg: CAD leg that fails.
Limit referenceLimit(const Ref &ref, const Limits &limits, float margin, int &leg);

// Optional time budget for Solver::solve. now() is any free-running tick counter (DWT cycles in
// the firmware). Once now()-start > limit the solver starts no further horizon step, drops the
// candidate plan in progress and returns the best plan already checked, or Infeasible. The check
// runs before every step, so a solve overruns limit by at most one step (two model evaluations).
struct Budget {
    uint32_t (*now)();
    uint32_t start, limit;
    bool expired() const { return now()-start>limit; }
};
struct SolveStats {
    uint16_t evaluations=0;  // kinematics evaluations, the expensive part of model()
    uint8_t candidates=0;    // candidate plans started
    bool timedOut=false;     // stopped by the Budget
    bool torqueScaled=false; // the torque cap scaled the first step of the returned plan (NMPC_CMD v14)
};

enum class Result { Tracking, Reduced, Braking, Infeasible };
class Solver {
public:
    void reset();
    Result solve(const State &measured, const Ref (&ref)[horizon+1],
                 const Limits &limits, float first[3], const Budget *budget=nullptr);
    const SolveStats &stats() const { return stats_; }
private:
    struct Gain { float q, v, inverseH, p00, p01, p11; };
    // cappedGains: a 10x acceleration weight, used while Limits::torque caps the torque (NMPC_CMD v14).
    Gain gains[horizon]{}, cappedGains[horizon]{};
    float feed[horizon][3]{}, warm[horizon][3]{}, trial[horizon][3]{}, best[horizon][3]{};
    SolveStats stats_{};
};
}
