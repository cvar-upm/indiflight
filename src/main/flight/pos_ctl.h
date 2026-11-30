/*
 * Multirotor position mode. PID for accel, dynamic inversion for attitude.
 *
 * Copyright 2023 Till Blaha (Delft University of Technology)
 * Copyright 2024 Robin Ferede (Delft University of Technology)
 *     Improved dynamic inversion code that maps desired accel to attitude.
 *
 * This file is part of Indiflight.
 *
 * Indiflight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Indiflight is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.
 *
 * If not, see <https://www.gnu.org/licenses/>.
 */


#include "common/maths.h"
#include "common/time.h"
#include "config/config.h"

#pragma once

typedef struct positionProfile_s {
    uint8_t horz_p; // m/s/s per m * 10
    uint8_t horz_i; // m/s/s per m/s * s  * 10
    uint8_t horz_d; // m/s/s per m/s * 10
    uint16_t horz_max_v; // cm/s 
    uint16_t horz_max_a; // cm/s/s  FIXME: are box shaped constraints what we want?
    uint16_t emerg_horz_max_a; // cm/s/s, replaces horz_max_a while emergency hover arrests motion
    uint16_t emerg_horz_d_scale; // %, scales horz_d while emergency hover arrests motion
    uint8_t max_tilt;   // in automatic flight in deg (0, 180)
    uint8_t vert_p; // m/s/s per m * 10
    uint8_t vert_i; // m/s/s per m/s * s  * 10
    uint8_t vert_d; // m/s/s per m/s * 10
    uint16_t vert_max_v_up; // cm/s 
    uint16_t vert_max_v_down; // cm/s 
    uint16_t vert_max_a_up; // cm/s/s
    uint16_t vert_max_a_down; // cm/s/s
    uint8_t yaw_p; // deg/s per deg * 10
    uint8_t weathervane_p; // deg/s per deg * 10
    uint16_t weathervane_min_v; // cm/s min speed to use weathervaneing
    uint8_t use_spf_attenuation;  // bool: enable correcting thrust setpoint if target attitude has not yet been reached
    uint8_t use_lateral_thrust;   // bool: fully actuated airframe, hold level attitude and command lateral specific force
    // --- inaccessible from CLI / dump files for now
    uint16_t vert_max_iterm; // cm/s
    uint16_t horz_max_iterm; // cm/s
} positionProfile_t;

typedef struct positionRuntime_s {
    float horz_p; // m/s/s per m 
    float horz_i; // m/s/s per m/s * s
    float horz_d; // m/s/s per m/s
    float horz_max_v; // m/s
    float horz_max_a; // m/s/s
    float emerg_horz_max_a; // m/s/s
    float emerg_horz_d; // m/s/s per m/s
    float max_tilt;   // rad
    float horz_max_iterm; // m/s
    float vert_p; // m/s/s per m
    float vert_i; // m/s/s per m/s * s
    float vert_d; // m/s/s per m/s
    float vert_max_v_up; // m/s 
    float vert_max_v_down; // m/s 
    float vert_max_a_up; // m/s/s
    float vert_max_a_down; // m/s/s
    float vert_max_iterm; // m/s
    float yaw_p; // deg/s per deg
    float weathervane_p; // deg/s per deg
    float weathervane_min_v; // m/s min speed to use weathervaneing
    bool use_spf_attenuation;
    bool use_lateral_thrust;
    bool arrest_motion; // if true, command zero velocity until it is reached
    bool arrest_z_motion_only; // if true, only command zero velocity in z direction
} positionRuntime_t;

#define POSITION_PROFILE_COUNT 3
PG_DECLARE_ARRAY(positionProfile_t, POSITION_PROFILE_COUNT, positionProfiles);

void posCtlInit(void);

#define DEADRECKONING_TIMEOUT_HOLD_POSITION_US  2000000  // 1 sec
#define DEADRECKONING_TIMEOUT_DESCEND_SLOWLY_US 3500000  // 2.5 sec

// Commanded speed below which POSITION is taken to ask for no limit of its
// own, rather than for a crawl. AS2 sends zero to mean exactly that.
#define POS_MIN_COMMANDED_SPEED        0.2f     // m/s

// Age past which a velocity, attitude or acro setpoint stops being tracked
#define SETPOINT_TIMEOUT_US            200000   // 0.2 sec

#define EMERG_HOVER_MAX_V_HORZ                 1.0f     // m/s
// stick limits once the pilot takes over emergency hover; a profile can raise
// them with e.g. "#define EMERG_HOVER_MAX_V_DOWN=2.0f"
#ifndef EMERG_HOVER_MAX_V_UP
#define EMERG_HOVER_MAX_V_UP                   0.5f     // m/s
#endif
#ifndef EMERG_HOVER_MAX_V_DOWN
#define EMERG_HOVER_MAX_V_DOWN                 0.5f     // m/s
#endif
#define EMERG_HOVER_TAKEOVER_THROTTLE_BAND     50.f     // us
// 1: the emergency hover switch hands the sticks to the pilot at once,
// 0: the pilot must first centre the throttle (EMERG_HOVER_TAKEOVER_THROTTLE_BAND) and move a stick
#ifndef EMERG_HOVER_SWITCH_TAKEOVER
#define EMERG_HOVER_SWITCH_TAKEOVER            0
#endif

#define ARREST_MOTION_VEL_THRESHOLD            0.5f     // m/s

#define STICK_TAKEOVER_OFF                     0
#define STICK_TAKEOVER_EMERG_HOVER             1
#define STICK_TAKEOVER_ALWAYS                  2
#ifndef STICK_TAKEOVER_MODE
#define STICK_TAKEOVER_MODE                    STICK_TAKEOVER_ALWAYS
#endif
#if STICK_TAKEOVER_MODE < STICK_TAKEOVER_OFF || STICK_TAKEOVER_MODE > STICK_TAKEOVER_ALWAYS
#error "STICK_TAKEOVER_MODE must be 0, 1 or 2"
#endif

extern positionRuntime_t posRuntime;
void initPositionRuntime();
void changePositionProfile(uint8_t profileIndex);

extern fp_vector_t accSpNedFromPos;
extern fp_quaternion_t attSpNedFromPos;
extern fp_vector_t spfSpBodyFromPos;
extern fp_vector_t rateSpBodyFromPos;

void posConstrainVelSp(float maxHorzV);
void resetIterms();
void posArrestMotion();
void posArrestZMotionOnly();
void updatePosCtl(timeUs_t current);
bool isManualTakeover(void);
void clearManualTakeover(void);
void requestEmergHover(void);
bool isEmergHoverLatched(void);
void posGetVelSpNedFromPosSp(void);
void posGetVelSpNedFromSticks(float maxHorzV, float maxUpV, float maxDownV);
void posGetAccSpNed(timeUs_t current);
void posGetAttSpNedAndSpfSpBody(timeUs_t current);
