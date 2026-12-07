#pragma once
#include "systemConfig.h"
#include "ArmTravelLimits.h"
#include <cstdint>

// Physical M1/M2/M3 order. Angles are hundredths of a degree, down positive.
// Limits come from params/RobotDelta_JointTravel.m via the generated ArmTravelLimits.h.
namespace ArmTravel {
constexpr int32_t tableClearance = ArmTravelLimits::clearance;
constexpr int32_t maxSpan = ArmTravelLimits::maxSpan;
constexpr int32_t countsPerTurn = ENC_COUNTS_PER_MOTOR_REV * ENC_GEAR_RATIO;
// Encoder CNT per STEP as a reduced fraction: 4000/1600 = 5/2, so one STEP is 2.5 CNT.
constexpr int32_t gcd(int32_t a, int32_t b) { return b ? gcd(b, a % b) : a; }
constexpr int32_t stepGcd = gcd(static_cast<int32_t>(ENC_COUNTS_PER_MOTOR_REV), static_cast<int32_t>(MOTOR_STEPS_PER_REV));
constexpr int32_t stepCountsNum = static_cast<int32_t>(ENC_COUNTS_PER_MOTOR_REV) / stepGcd;
constexpr int32_t stepCountsDen = static_cast<int32_t>(MOTOR_STEPS_PER_REV) / stepGcd;
// Nearest CNT for a STEP count, halves away from zero, so a travel span never rounds short.
constexpr int64_t stepsToCounts(int64_t steps) {
    const int64_t scaled = steps * stepCountsNum;
    return (scaled >= 0 ? scaled + stepCountsDen / 2 : scaled - stepCountsDen / 2) / stepCountsDen;
}
static_assert(stepsToCounts(1) * stepCountsDen >= stepCountsNum && stepsToCounts(-1) == -stepsToCounts(1),
              "STEP to CNT rounding");
constexpr int32_t tableContact(unsigned axis) { return ArmTravelLimits::tableContact[axis]; }
constexpr int32_t operatingMax(unsigned axis) { return tableContact(axis) - tableClearance; }
// Angle at each upper switch's final slow contact, the working origin. Each HOME from the table
// sets it to the table angle minus the CNT travelled (GROUP_HOME v4, XX_home.cpp); otherwise to the
// nominal angle: params (upperSwitch), or '%' over UART for the current session only (RAM).
inline int32_t edgeAngle[3] = {ArmTravelLimits::upperSwitch[0], ArmTravelLimits::upperSwitch[1],
                               ArmTravelLimits::upperSwitch[2]};
inline int32_t nominalEdge[3] = {ArmTravelLimits::upperSwitch[0], ArmTravelLimits::upperSwitch[1],
                                 ArmTravelLimits::upperSwitch[2]};

constexpr int32_t lowerFrom(unsigned axis, int32_t edge) {
    return edge + maxSpan < operatingMax(axis) ? edge + maxSpan : operatingMax(axis);
}
// Same formula as lib/rd_joint_travel_limits.m; the generator precomputes the expected result.
static_assert(lowerFrom(0, ArmTravelLimits::upperSwitch[0]) == ArmTravelLimits::lowerLimit[0] &&
              lowerFrom(1, ArmTravelLimits::upperSwitch[1]) == ArmTravelLimits::lowerLimit[1] &&
              lowerFrom(2, ArmTravelLimits::upperSwitch[2]) == ArmTravelLimits::lowerLimit[2],
              "ArmTravel formula differs from tools/sync_joint_limits.py");

// CNT to the nearest 0.01 deg of arm angle (halves away from zero).
inline int32_t centiDegFromCounts(int64_t counts) {
    const int64_t scaled = counts * 36000;
    const int32_t half = countsPerTurn / 2;
    return static_cast<int32_t>((scaled + (scaled >= 0 ? half : -half)) / countsPerTurn);
}
inline int32_t angleCentiDeg(unsigned axis, int64_t downCounts) {
    return edgeAngle[axis] + centiDegFromCounts(downCounts);
}
// CNT from the table up to a switch at the nominal angle, nearest (11.65/11.00/13.15 deg chosen 04/12/2026:
// 4517/4756/4628; measured 01/12/2026: 4472/4766/4639).
inline int64_t tableTravelCounts(unsigned axis) {
    const int64_t scaled = static_cast<int64_t>(tableContact(axis) - nominalEdge[axis]) * countsPerTurn;
    return (scaled + (scaled >= 0 ? 18000 : -18000)) / 36000;
}

inline int32_t lowerAngle(unsigned axis) { return lowerFrom(axis, edgeAngle[axis]); }
inline int32_t maxDownCounts(unsigned axis) {
    // Round inward: even one count beyond this value exceeds the limit.
    return (lowerAngle(axis) - edgeAngle[axis]) * countsPerTurn / 36000;
}
inline bool within(unsigned axis, int64_t downCounts) {
    return downCounts >= 0 && downCounts <= maxDownCounts(axis);
}
}
