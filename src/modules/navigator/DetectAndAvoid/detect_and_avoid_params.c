/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file detect_and_avoid_params.c
 *
 * Parameters for detect and avoid. Standards supported: F3442, Crosstrack error-based
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

/**
 * Enable DAA module
 *
 * @min 0
 * @max 1
 *
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_EN, 1);

/**
 * DAA notification period for status
 *
 * Time between notifications for most urgent conflict.
 *
 * @min 0
 * @max 600
 * @unit s
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_NOTIF_STATE, 20);

/**
 * DAA stale conflict timeout
 *
 * Time after which a conflict is removed from the buffer if no new data arrived.
 *
 * @min 1
 * @max 120
 * @unit s
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_TRAFF_TOUT, 20);

/**
 * Standard used for DAA
 *
 * 0: use Crosstrack. This preserves the legacy upstream traffic avoidance behavior and uses NAV_TRAFF_* parameters.
 * 1: use F3442 standard, set F34_* params. Supports 4 levels of conflicts by checking 4 volumes.
 *
 * @min 0
 * @max 1
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_STANDARD, 1);


/**
 * Default vertical speed of other aircraft
 *
 * The vertical speed reported by transponder modules cannot always be trusted.
 * If DAA_EN_DFLT_VEL is enabled, overwrite the other aircraft's reported vertical velocity and use DAA_DFLT_VEL.
 *
 * @unit m/s
 * @min 0
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_FLOAT(DAA_DFLT_VEL, 10);


/**
 * If enabled, ignore other aircraft's reported vertical velocity and use DAA_EN_DFLT_VEL.
 *
 * @min 0
 * @max 1
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_EN_DFLT_VEL, 1);

// Possible actions must match the ones defined in detect_and_avoid msg
/**
 * Set low conflict level action
 *
 * Triggers an automated action if the low conflict level is breached.
 * Low conflict level boundaries are defined by the DAA standards (e.g. F34 or CTR)
 *
 * @value 0 Disabled
 * @value 1 Warn only
 * @value 2 Position Hold mode
 * @value 3 Return mode
 * @value 4 Land mode
 * @value 5 Terminate
 *
 * @min 0
 * @max 5
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_LVL_LOW_ACT, 1);


// Possible actions must match the ones defined in detect_and_avoid msg
/**
 * Set medium conflict level action
 *
 * Triggers an automated action if the medium conflict level is breached.
 * Medium conflict level boundaries are defined by the DAA standards (e.g. F34 or CTR)
 *
 * @value 0 Disabled
 * @value 1 Warn only
 * @value 2 Position Hold mode
 * @value 3 Return mode
 * @value 4 Land mode
 * @value 5 Terminate
 *
 * @min 0
 * @max 5
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_LVL_MED_ACT, 1);


// Possible actions must match the ones defined in detect_and_avoid msg
/**
 * Set high conflict level action
 *
 * Triggers an automated action if the high conflict level is breached.
 * High conflict level boundaries are defined by the DAA standards (e.g. F34 or CTR)
 *
 * @value 0 Disabled
 * @value 1 Warn only
 * @value 2 Position Hold mode
 * @value 3 Return mode
 * @value 4 Land mode
 * @value 5 Terminate
 *
 * @min 0
 * @max 5
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_LVL_HIGH_ACT, 1);


// Possible actions must match the ones defined in detect_and_avoid msg
/**
 * Set critical conflict level action
 *
 * Triggers an automated action if the critical conflict level is breached.
 * Critical conflict level boundaries are defined by the DAA standards (e.g. F34 or CTR)
 *
 * @value 0 Disabled
 * @value 1 Warn only
 * @value 2 Position Hold mode
 * @value 3 Return mode
 * @value 4 Land mode
 * @value 5 Terminate
 *
 * @min 0
 * @max 5
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(DAA_LVL_CRIT_ACT, 1);


/**
 * Set F3442 critical conflict level cylinder radius
 *
 * In F3442 Standard, the critical conflict level corresponds to the Near Mid-Air Collision (NMAC) volume
 * If two aircraft's NMAC zone overlap, the action defined in DAA_LVL_CRIT_ACT is triggered.
 * In F3442 standard, a NMAC occurs when two aircraft come within 100ft (31m) vertically and 500ft (153m) horizontally of each other while in flight.
 *
 * @unit m
 * @min 10
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_FLOAT(F34_LVL_CRIT_RAD, 77);


/**
 * Set F3442 critical conflict level cylinder height
 *
 * In F3442 Standard, the critical conflict level corresponds to the Near Mid-Air Collision (NMAC) volume
 * If two aircraft's NMAC zone overlap, the action defined in DAA_LVL_CRIT_ACT is triggered.
 * In F3442 standard, a NMAC occurs when two aircraft come within 100ft (31m) vertically and 500ft (153m) horizontally of each other while in flight.
 *
 * @unit m
 * @min 10
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_FLOAT(F34_LVL_CRIT_HGT, 16);


/**
 * Set F3442 high conflict level cylinder radius
 *
 * In F3442 Standard, the high conflict level corresponds to the Well Clear (WC) volume
 * If two aircraft's WC zone overlap, the action defined in DAA_LVL_HIGH_ACT is triggered.
 * In F3442 standard, a WC occurs when two aircraft come within 2000ft (77m) vertically and 6250ft (610m) horizontally of each other while in flight.
 *
 * @unit m
 * @min 10
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_FLOAT(F34_LVL_HIGH_RAD, 305);


/**
 * Set F3442 high conflict level cylinder height
 *
 * In F3442 Standard, the high conflict level corresponds to the Well Clear (WC) volume
 * If two aircraft's WC zone overlap, the action defined in DAA_LVL_HIGH_ACT is triggered.
 * In F3442 standard, a WC occurs when two aircraft come within 2000ft (77m) vertically and 6250ft (610m) horizontally of each other while in flight.
 *
 * @unit m
 * @min 10
 *
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_FLOAT(F34_LVL_HIGH_HGT, 39);

/**
 * Latency time to calculate the medium conflict level cylinder
 *
 * The latency time is design to ensure the DAA system has time to avoid an NMAC breach.
 * It is used to calculate the medium conflict level cylinder:
 * Radius: F34_LVL_CRIT_RAD + aircraft's speed * F34_LVL_MED_TIME, and height: F34_LVL_CRIT_HGT + aircraft's speed * F34_LVL_MED_TIME
 * If two aircraft's zone overlap, the action defined in DAA_LVL_MED_ACT is triggered.

 *
 * @unit s
 * @min 0
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(F34_LVL_MED_TIME, 33);


/**
 * Latency time to calculate the low conflict level cylinder
 *
 * The latency time is design to ensure the DAA system has time to avoid a WC breach.
 * It is used to calculate the low conflict level cylinder:
 * Radius: F34_LVL_HIGH_RAD + aircraft's speed * F34_LVL_LOW_TIME, and height: F34_LVL_HIGH_HGT + aircraft's speed * F34_LVL_LOW_TIME
 * If two aircraft's zone overlap, the action defined in DAA_LVL_LOW_ACT is triggered.
 *
 * @unit s
 * @min 0
 * @reboot_required true
 * @group Detect and Avoid
 */
PARAM_DEFINE_INT32(F34_LVL_LOW_TIME, 33);
