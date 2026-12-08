#ifndef ENCODER_TXS_SYSTEM_CONFIG_H
#define ENCODER_TXS_SYSTEM_CONFIG_H
#include "main.h"
#define AXIS_COUNT 3U
#define ENC_COUNTS_PER_MOTOR_REV 4000L
#define ENC_GEAR_RATIO 10L
// CZ880 DIP SW1 ON, SW2 OFF, SW3 ON, SW4 ON = 1600 STEP/rev (28/11/2026; was 800 = OFF,ON,ON,ON).
// 1 STEP = 2.5 encoder CNT: convert with ArmTravel::stepsToCounts(), never an integer ratio.
// The pulse counts and rates below are twice the 800 STEP/rev values: same angles and speeds.
#define MOTOR_STEPS_PER_REV 1600U
#define MOTOR_DEFAULT_PULSES 160U
#define MOTOR_MAX_MOVE_PULSES 160000U
#define MOTOR_DEFAULT_HZ 200U
#define MOTOR_MIN_HZ 50U
// 16 kHz = 600 motor rpm, the speed of the user's former 8000 Hz limit at 800 STEP/rev
// (user's choice 27/11/2026). Three-axis timing at this rate has not been measured on the board.
#define MOTOR_MAX_HZ 16000U
#define MOTOR_FREQUENCY_STEP_HZ 100U
#define MOTOR_COUNTER_HZ 1000000U
// Largest scheduled job (one NMPC frame, rising edge per STEP); MultiAxisStep buffers it.
#define MOTOR_SCHEDULE_PULSES 160U
// DIR/ENA setup LOW before the first STEP after arm or a DIR change (not between
// consecutive same-direction batches, so the NMPC STEP stream stays evenly spaced).
#define MOTOR_START_DELAY_US 3000U
#define COMM_REPORT_PERIOD_MS 200U
#define COMM_TX_TIMEOUT_MS 30U
#define COMM_RX_BUFFER_BYTES 128U
// 3-wire CTHT: VCC=3.3 V, GND, SIGNAL to HOME GPIO (input pull-up).
// Display fallback until this axis has a verified polarity in Flash.
#define HOME_ACTIVE_HIGH_AXIS1 1
#define HOME_ACTIVE_HIGH_AXIS2 1
#define HOME_ACTIVE_HIGH_AXIS3 1
// j<number> stores per-phase search budget AND currently selected DIR.
// Same angular speeds and distances as the HOME validated at 800 STEP/rev (26-27/11/2026).
#define HOME_FAST_HZ 200U
#define HOME_SEEK_HZ 240U
#define HOME_SLOW_HZ 100U
#define HOME_MAX_SEARCH_PULSES 4000U
#define HOME_CLEARANCE_PULSES 40U
// Coupled Delta: trial limits for a HOME from the table, to validate on hardware. Once an arm has
// reached its switch, the others may also travel the difference of their table travels (XX_home.cpp
// switchAllowance, 28/11/2026: M2 22 deg vs M1/M3 14 deg = 889 CNT; 14 deg each 30/11/2026; from the
// table 4472/4766/4639 CNT measured 01/12/2026: M3 167 CNT and M2 294 CNT more than M1).
#define HOME_GROUP_MAX_SPREAD_COUNTS 800L
#define HOME_GROUP_LOCAL_SEARCH_PULSES 120U
#define HOME_DEBOUNCE_MS 10U
#define HOME_WATCH_PERIOD_MS 100U
#define HOME_SETTLE_MS 100U
// Final SLOW contact: the origin is set only once the encoder stays within +-HOME_STILL_COUNTS
// for HOME_STILL_MS. The closed-loop driver keeps finishing its lag after the last STEP: on the
// robot (28/11/2026) arms crept 8-10 CNT up after the origin. After HOME_STILL_TIMEOUT_MS from
// the stop the origin is set anyway (a dithering driver never stands perfectly still).
#define HOME_STILL_COUNTS 1L
#define HOME_STILL_MS 100U
#define HOME_STILL_TIMEOUT_MS 1500U
#define HOME_CONTACT_DRIFT_COUNTS 50L
#define HOME_HELD_UP_TOLERANCE_COUNTS 20L
#define HOME_STALL_MS 500U
#define HOME_FOLLOW_ERROR_COUNTS 200L
#define HOME_PROGRESS_MIN_PULSES 20U
// Table reference (GROUP_HOME v4, XX_home.cpp): e latches each newly armed arm's count where it rests,
// on the table before a HOME. A HOME uses it only if the arm moved at most HOME_TABLE_SETTLE_COUNTS
// between e and h (the driver snaps the rotor on ENA LOW: -30/-13/-3 CNT on the robot 04/12/2026)
// and its travel up to the final contact is within HOME_TABLE_WINDOW_COUNTS (1 deg, 05/12/2026; was 0.5 deg)
// of the nominal one (table angle minus nominal CTHT angle); otherwise it keeps the nominal CTHT angle.
// M1 travelled 4460-4473 CNT on the robot (01-04/12/2026), 44-57 CNT short of its nominal 4517.
#define HOME_TABLE_SETTLE_COUNTS 60L
#define HOME_TABLE_WINDOW_COUNTS 111L
#if (HOME_ACTIVE_HIGH_AXIS1!=0 && HOME_ACTIVE_HIGH_AXIS1!=1) || (HOME_ACTIVE_HIGH_AXIS2!=0 && HOME_ACTIVE_HIGH_AXIS2!=1) || (HOME_ACTIVE_HIGH_AXIS3!=0 && HOME_ACTIVE_HIGH_AXIS3!=1)
#error "HOME active level must be 0 (LOW) or 1 (HIGH)"
#endif
// Encoder sign for DIR HIGH (f): arm moves down and CNT decreases.
// For DIR LOW (b), all three arms move up and CNT increases.
#define ENCODER_SIGN_AXIS1 (-1)
#define ENCODER_SIGN_AXIS2 (-1)
#define ENCODER_SIGN_AXIS3 (-1)
#if MOTOR_DEFAULT_HZ<MOTOR_MIN_HZ || MOTOR_DEFAULT_HZ>MOTOR_MAX_HZ
#error "Invalid motor frequency"
#endif
#if MOTOR_STEPS_PER_REV>ENC_COUNTS_PER_MOTOR_REV
#error "The encoder must resolve one STEP (at least 1 CNT per STEP)"
#endif
#if MOTOR_COUNTER_HZ!=1000000U
#error "STEP timing uses 1 MHz timer ticks as microseconds"
#endif
#if (ENCODER_SIGN_AXIS1!=1 && ENCODER_SIGN_AXIS1!=-1) || (ENCODER_SIGN_AXIS2!=1 && ENCODER_SIGN_AXIS2!=-1) || (ENCODER_SIGN_AXIS3!=1 && ENCODER_SIGN_AXIS3!=-1)
#error "Encoder signs must be +1 or -1"
#endif
#if HOME_SEEK_HZ>MOTOR_MAX_HZ || HOME_SEEK_HZ<MOTOR_MIN_HZ || HOME_FAST_HZ>MOTOR_MAX_HZ || HOME_SLOW_HZ>MOTOR_MAX_HZ || HOME_FAST_HZ==0 || HOME_SLOW_HZ==0
#error "Invalid home speed"
#endif
#endif
