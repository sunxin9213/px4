/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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
 * @file AdsbF3442.cpp
 *
 * Helper class to do detect and avoid based on F3442 standard
 *
 * @author Jonas Perolini <jonspero@me.com>
 */


#include "DaaF3442.h"

#include <math.h>

DaaF3442::DaaF3442() :
	ModuleParams(nullptr)
{
	updateParams();
}

void
DaaF3442::updateParams()
{
	ModuleParams::updateParams();
}

bool DaaF3442::try_setting_params()
{
	updateParams();

	const matrix::Vector2f nmac_bounds{_param_f34_lvl_critical_rad.get(), _param_f34_lvl_critical_hgt.get()};
	const matrix::Vector2f wc_bounds{_param_f34_lvl_high_rad.get(), _param_f34_lvl_high_hgt.get()};
	const float nmac_latency = _param_f34_lvl_medium_time.get();
	const float wc_latency = _param_f34_lvl_low_time.get();

	bool all_params_set = true;

	if (!is_vector2f_positive_and_finite(nmac_bounds)) {
		PX4_ERR("F34 lib: param update failed, invalid NMAC bounds");
		all_params_set = false;
	}

	if (!is_vector2f_positive_and_finite(wc_bounds)) {
		PX4_ERR("F34 lib: param update failed, invalid WC bounds");
		all_params_set = false;
	}

	if (all_params_set && !bounds_are_hierarchical(nmac_bounds, wc_bounds)) {
		PX4_ERR("F34 lib: param update failed, WC bounds must be >= NMAC bounds");
		all_params_set = false;
	}

	if (!is_latency_valid(nmac_latency)) {
		PX4_ERR("F34 lib: param update failed, invalid aug. NMAC latency");
		all_params_set = false;
	}

	if (!is_latency_valid(wc_latency)) {
		PX4_ERR("F34 lib: param update failed, invalid aug. WC latency");
		all_params_set = false;
	}

	if (!all_params_set) {
		return false;
	}

	_nmac_bounds = nmac_bounds;
	_wc_bounds = wc_bounds;
	_nmac_latency = nmac_latency;
	_wc_latency = wc_latency;

	PX4_DEBUG("F34 lib: _nmac_bounds set to (%.1f, %.1f)", (double)_nmac_bounds(0), (double)_nmac_bounds(1));
	PX4_DEBUG("F34 lib: _wc_bounds set to (%.1f, %.1f)", (double)_wc_bounds(0), (double)_wc_bounds(1));
	PX4_DEBUG("F34 lib: _nmac_latency set to %.1f", (double)_nmac_latency);
	PX4_DEBUG("F34 lib: _wc_latency set to %.1f", (double)_wc_latency);
	return true;
}

// Method to check if a point is within specified bounds
bool DaaF3442::is_in_bounds(const matrix::Vector2f &distance, const matrix::Vector2f &bounds)
{
	if (!is_vector2f_positive_and_finite(bounds)) {
		PX4_ERR("F34 lib: negative bounds");
		return false;
	}

	if (!is_vector2f_positive_and_finite(distance)) {
		PX4_ERR("F34 lib: negative distance");
		return false;
	}

	return distance(0) <= bounds(0) && distance(1) <= bounds(1);
}

// Calculate augmented bounds based on the speed of the aircraft and the latency
void DaaF3442::calculate_aircraft_conflict_volume(const matrix::Vector2f &base_bounds,
		const matrix::Vector2f &vel,
		const float latency, matrix::Vector2f &augmented_bounds)
{
	// Use absolute velocities to compute volume bounds
	const matrix::Vector2f abs_vel(fabsf(vel(0)), fabsf(vel(1)));
	const float abs_latency = fabsf(latency);
	augmented_bounds = base_bounds + abs_vel * abs_latency;
}

void DaaF3442::calculate_augmented_boundaries(const matrix::Vector2f &base_bounds,
		const matrix::Vector2f &uav_vel_hor_vert,
		const matrix::Vector2f &traffic_vel, const float latency, matrix::Vector2f &augmented_bounds)
{

	matrix::Vector2f uav_conflict_volume;
	matrix::Vector2f traffic_conflict_volume;
	calculate_aircraft_conflict_volume(base_bounds, uav_vel_hor_vert, latency, uav_conflict_volume);
	calculate_aircraft_conflict_volume(base_bounds, traffic_vel, latency, traffic_conflict_volume);

	augmented_bounds = uav_conflict_volume + traffic_conflict_volume;
}

matrix::Vector2f DaaF3442::get_componentwise_max(const matrix::Vector2f &first, const matrix::Vector2f &second)
{
	return matrix::Vector2f{fmaxf(first(0), second(0)), fmaxf(first(1), second(1))};
}

bool DaaF3442::bounds_are_hierarchical(const matrix::Vector2f &smaller_bounds, const matrix::Vector2f &larger_bounds)
{
	return smaller_bounds(0) <= larger_bounds(0) && smaller_bounds(1) <= larger_bounds(1);
}

CONFLICT_TYPE DaaF3442::calculate_conflict_type(const matrix::Vector2f &distance,
		const matrix::Vector2f &uav_vel_hor_vert,
		const matrix::Vector2f &traffic_vel)
{
	const matrix::Vector2f nmac_bounds = 2.f * _nmac_bounds;

	matrix::Vector2f aug_nmac_bounds;

	if (is_in_bounds(distance, nmac_bounds)) {
		PX4_DEBUG("F3442: NMAC breach");
		return CONFLICT_TYPE::NMAC;
	}

	const matrix::Vector2f wc_bounds = 2.f * _wc_bounds;

	if (is_in_bounds(distance, wc_bounds)) {
		PX4_DEBUG("F3442: WC breach");
		return CONFLICT_TYPE::WC;
	}

	calculate_augmented_boundaries(_nmac_bounds, uav_vel_hor_vert, traffic_vel, _nmac_latency, aug_nmac_bounds);
	// Keep the disabled-zone fallback correct when HIGH falls back to MEDIUM.
	aug_nmac_bounds = get_componentwise_max(aug_nmac_bounds, wc_bounds);

	if (is_in_bounds(distance, aug_nmac_bounds)) {
		PX4_DEBUG("F3442: AUG_NMAC breach");
		return CONFLICT_TYPE::AUG_NMAC;
	}

	matrix::Vector2f aug_wc_bounds;
	calculate_augmented_boundaries(_wc_bounds, uav_vel_hor_vert, traffic_vel, _wc_latency, aug_wc_bounds);
	// Keep the disabled-zone fallback correct when MEDIUM falls back to LOW.
	aug_wc_bounds = get_componentwise_max(aug_wc_bounds, aug_nmac_bounds);

	if (is_in_bounds(distance, aug_wc_bounds)) {
		PX4_DEBUG("F3442: AUG_WC breach");
		return CONFLICT_TYPE::AUG_WC;
	}

	return CONFLICT_TYPE::NONE;
}


uint8_t DaaF3442::get_daa_conflict_level(CONFLICT_TYPE conflict_type)
{
	uint8_t conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;

	switch (conflict_type) {

	case CONFLICT_TYPE::NMAC: {
			conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL;
			break;
		}

	case CONFLICT_TYPE::WC: {
			conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH;
			break;
		}

	case CONFLICT_TYPE::AUG_NMAC: {
			conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_MEDIUM;
			break;
		}

	case CONFLICT_TYPE::AUG_WC: {
			conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_LOW;
			break;
		}

	case CONFLICT_TYPE::NONE:
	default: {
			conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
		}

	}

	return conflict_level;
}


uint8_t DaaF3442::calculate_daa_stats(const aircraft_state_s &uav_state, const aircraft_state_s &traffic_state,
				      daa_stats_s &daa_stats)
{
	float horizontal_dist, vertical_dist;
	get_distance_to_point_global_wgs84(uav_state.lat_lon(0), uav_state.lat_lon(1), uav_state.altitude,
					   traffic_state.lat_lon(0), traffic_state.lat_lon(1), traffic_state.altitude, &horizontal_dist, &vertical_dist);

	daa_stats.aircraft_dist_hor = horizontal_dist;
	daa_stats.aircraft_dist_vert = vertical_dist;
	daa_stats.expected_min_dist_time_sec = 0.f; // No prediction, set min time to now

	matrix::Vector2f distance(fabsf(horizontal_dist), fabsf(vertical_dist));

	return get_daa_conflict_level(calculate_conflict_type(distance, uav_state.hor_vert_velocity,
				      traffic_state.hor_vert_velocity));
}
