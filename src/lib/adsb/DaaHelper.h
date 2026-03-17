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
 * @file DaaTemplateClass.h
 * @brief Template class for DAA standards
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <sys/types.h>
#include <math.h>
#include <matrix/math.hpp>
#include <px4_platform_common/defines.h>

struct aircraft_state_s {
	matrix::Vector2d lat_lon;
	float altitude;
	matrix::Vector3f velocity_ned;
	float heading;
};

struct daa_stats_s {
	float aircraft_dist_hor;
	float aircraft_dist_vert;
	float expected_min_dist_time_sec;
};

/* Helper functions to ensure inputs are valid */
// TODO: this needs to use Matrix lib improvements e.g. isAllFinite
// When using isAllFinite, the functions not used anymore can be removed
inline bool is_vector2f_positive(const matrix::Vector2f &vect) {return (vect(0) >= 0 && vect(1) >= 0);};
inline bool is_vector2f_finite(const matrix::Vector2f &vect) {return (PX4_ISFINITE(vect(0)) && PX4_ISFINITE(vect(1)));};
inline bool is_vector3f_finite(const matrix::Vector3f &vect) {return (PX4_ISFINITE(vect(0)) && PX4_ISFINITE(vect(1)) && PX4_ISFINITE(vect(2)));};
inline bool is_vector2f_positive_and_finite(const matrix::Vector2f &bounds) {return (is_vector2f_positive(bounds) && is_vector2f_finite(bounds));};
inline bool is_latency_valid(const float latency) {return (latency >= 0 && PX4_ISFINITE(latency));};
inline float calculate_horizontal_speed(const matrix::Vector3f &velocity_ned)
{
	return hypotf(velocity_ned(0), velocity_ned(1));
}

inline float calculate_vertical_speed_magnitude(const matrix::Vector3f &velocity_ned)
{
	return fabsf(velocity_ned(2));
}

inline matrix::Vector2f calculate_horizontal_vertical_speed_magnitudes(const aircraft_state_s &aircraft_state)
{
	return matrix::Vector2f(calculate_horizontal_speed(aircraft_state.velocity_ned),
				calculate_vertical_speed_magnitude(aircraft_state.velocity_ned));
}

inline float calculate_speed_magnitude(const matrix::Vector3f &velocity_ned)
{
	return sqrtf(velocity_ned(0) * velocity_ned(0) + velocity_ned(1) * velocity_ned(1) + velocity_ned(2) * velocity_ned(2));
}

inline float calculate_relative_uav_traffic_speed(const aircraft_state_s &uav_state, const aircraft_state_s &traffic_state)
{
	const float xyz_traffic_speed = calculate_speed_magnitude(traffic_state.velocity_ned);
	const float xyz_uav_speed = calculate_speed_magnitude(uav_state.velocity_ned);

	// Assume worst-case scenario, uav and traffic pointing at each other
	return xyz_traffic_speed + xyz_uav_speed;
};

class DaaTemplateClass
{
public:
	DaaTemplateClass() = default;
	virtual ~DaaTemplateClass() = default;

	virtual uint8_t calculate_daa_stats(const aircraft_state_s &uav, const aircraft_state_s &traffic, daa_stats_s &daa_stats) = 0;
};
