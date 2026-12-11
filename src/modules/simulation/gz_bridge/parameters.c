/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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
 * Simulator Gazebo bridge enable
 *
 * @boolean
 * @reboot_required true
 * @group UAVCAN
 */
PARAM_DEFINE_INT32(SIM_GZ_EN, 0);

/**
 * Simulated GPS output rate
 *
 * Rate the gz bridge passes navsat samples on at (the navsat sensor itself runs at its sdf
 * update_rate, 30 Hz on most models, so the effective rate is at most that).
 *
 * @unit Hz
 * @min 1
 * @max 30
 * @decimal 1
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_RATE, 10.0f);

/**
 * Simulated GPS output delay
 *
 * Time between a GPS sample and its publication. Set EKF2_GPS_DELAY to match.
 *
 * @unit ms
 * @min 0
 * @max 500
 * @decimal 0
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_DELAY, 110.0f);

/**
 * Simulated GPS horizontal wander
 *
 * Standard deviation of the slowly varying (Gauss-Markov) horizontal position error, per axis.
 * About 0.5-1 m for a multi-band receiver without RTK, a few cm with RTK.
 *
 * @unit m
 * @min 0
 * @max 10
 * @decimal 2
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_H_SD, 0.7f);

/**
 * Simulated GPS vertical wander
 *
 * Standard deviation of the slowly varying (Gauss-Markov) vertical position error.
 *
 * @unit m
 * @min 0
 * @max 20
 * @decimal 2
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_V_SD, 1.5f);

/**
 * Simulated GPS wander correlation time
 *
 * @unit s
 * @min 1
 * @max 3600
 * @decimal 0
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_TAU, 120.0f);

/**
 * Simulated GPS position white noise
 *
 * Standard deviation of the sample-to-sample position noise (horizontal; vertical is 1.5x).
 *
 * @unit m
 * @min 0
 * @max 5
 * @decimal 2
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_WN, 0.05f);

/**
 * Simulated GPS velocity noise
 *
 * Standard deviation of the white velocity noise (horizontal; vertical is 1.5x).
 *
 * @unit m/s
 * @min 0
 * @max 2
 * @decimal 2
 * @group Simulator
 */
PARAM_DEFINE_FLOAT(SIM_GPS_VEL_SD, 0.05f);
