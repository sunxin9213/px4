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
 * @file Crosstrack.cpp
 *
 * Helper class to do detect and avoid based on crosstrack distance
 *
 * @author Jonas Perolini <jonspero@me.com>
 */


#include "DaaCrosstrack.h"

DaaCrosstrack::DaaCrosstrack() :
	ModuleParams(nullptr)
{
	updateParams();
}

void
DaaCrosstrack::updateParams()
{
	ModuleParams::updateParams();
}

bool DaaCrosstrack::try_setting_params()
{
	updateParams();

	bool all_params_set = true;

	if (!try_setting_crosstrack_separation(_param_nav_traff_a_hor.get())) {
		all_params_set = false;
	}

	if (!try_setting_vertical_separation(_param_nav_traff_a_ver.get())) {
		all_params_set = false;
	}

	if (!try_setting_collision_time_threshold(_param_nav_traff_coll_t.get())) {
		all_params_set = false;
	}

	return all_params_set;
}

bool DaaCrosstrack::try_setting_crosstrack_separation(const float separation)
{
	if (!PX4_ISFINITE(separation) || separation <= 0.f) {
		PX4_ERR("CRT lib: param update failed, invalid crosstrack separation");
		return false;

	}

	_crosstrack_separation = separation;
	PX4_DEBUG("CRT lib: _crosstrack_separation set to %.1f", (double)_crosstrack_separation);
	return true;
};

bool DaaCrosstrack::try_setting_vertical_separation(const float separation)
{
	if (!PX4_ISFINITE(separation) || separation <= 0.f) {
		PX4_ERR("CRT lib: param update failed, invalid vertical separation");
		return false;

	}

	_vertical_separation = separation;
	PX4_DEBUG("CRT lib: _vertical_separation set to %.1f", (double)_vertical_separation);
	return true;
}

bool DaaCrosstrack::try_setting_collision_time_threshold(const float time)
{
	if (!PX4_ISFINITE(time) || time < 0.f) {
		PX4_ERR("CRT lib: param update failed, invalid collision time");
		return false;

	}

	_collision_time_threshold = time;
	PX4_DEBUG("CRT lib: _collision_time_threshold set to %.1f", (double)_collision_time_threshold);
	return true;
}

uint8_t DaaCrosstrack::calculate_daa_stats(const aircraft_state_s &uav_state, const aircraft_state_s &traffic_state,
		daa_stats_s &daa_stats)
{
	if (!PX4_ISFINITE(traffic_state.heading)) {
		PX4_DEBUG("CRT lib: invalid traffic heading");
		daa_stats = {};
		return detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
	}

	float d_hor, d_vert;
	get_distance_to_point_global_wgs84(uav_state.lat_lon(0), uav_state.lat_lon(1), uav_state.altitude,
					   traffic_state.lat_lon(0), traffic_state.lat_lon(1), traffic_state.altitude, &d_hor, &d_vert);

	const float xyz_traffic_speed = sqrtf(traffic_state.hor_vert_velocity(0) * traffic_state.hor_vert_velocity(0) +
					      traffic_state.hor_vert_velocity(1) * traffic_state.hor_vert_velocity(1));

	const float xyz_uav_speed = sqrtf(uav_state.hor_vert_velocity(0) * uav_state.hor_vert_velocity(
			0) + uav_state.hor_vert_velocity(1) * uav_state.hor_vert_velocity(1));

	//assume always pointing at each other
	const float relative_uav_traffic_speed = xyz_traffic_speed + xyz_uav_speed;


	// Predict until the vehicle would have passed this system at its current speed
	const float prediction_distance = d_hor + TRAFFIC_TO_UAV_DISTANCE_EXTENSION;

	double end_lat, end_lon;
	waypoint_from_heading_and_distance(traffic_state.lat_lon(0), traffic_state.lat_lon(1),
					   traffic_state.heading, prediction_distance, &end_lat, &end_lon);

	// TODO: this info should be returned as well
	crosstrack_error_s crosstrack_error{};
	const bool line_distance_valid = !get_distance_to_line(crosstrack_error, uav_state.lat_lon(0),
					 uav_state.lat_lon(1), traffic_state.lat_lon(0),
					 traffic_state.lat_lon(1), end_lat,
					 end_lon);
	const bool cs_distance_conflict_threshold = line_distance_valid
			&& (!crosstrack_error.past_end)
			&& (fabsf(crosstrack_error.distance) < _crosstrack_separation);

	const float vertical_separation = fabsf(uav_state.altitude - traffic_state.altitude);
	const bool _crosstrack_separation_check = (vertical_separation <
			_vertical_separation);

	bool collision_time_check = false;

	const float d_xyz = sqrtf(d_hor * d_hor + d_vert * d_vert);
	float time_to_collsion = 0.f;

	if (relative_uav_traffic_speed > FLT_EPSILON) {
		time_to_collsion =  d_xyz / relative_uav_traffic_speed;
		collision_time_check = (time_to_collsion < _collision_time_threshold);
	}

	daa_stats.aircraft_dist_hor = line_distance_valid ? crosstrack_error.distance : d_hor;
	daa_stats.aircraft_dist_vert = vertical_separation;
	daa_stats.expected_min_dist_time_sec = time_to_collsion;

	const bool conflict_detected = (cs_distance_conflict_threshold && _crosstrack_separation_check
					&& collision_time_check);

	if (!conflict_detected) {
		return detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
	}

	// This standard only has one level. Arbitrarily set to high.
	return detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH;
}
