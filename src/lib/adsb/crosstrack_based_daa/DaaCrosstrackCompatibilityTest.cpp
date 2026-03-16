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

#include <gtest/gtest.h>

#include "../AdsbConflict.h"

#include <parameters/param.h>

#include <array>
#include <cmath>

namespace
{
struct LegacyDaaStats {
	bool conflict{false};
	float aircraft_dist_hor{0.f};
	float aircraft_dist_vert{0.f};
	float expected_min_dist_time{0.f};
};

struct CompatibilityCase {
	const char *name;
	float traffic_distance_m;
	float traffic_bearing_deg;
	float traffic_heading_deg;
	float traffic_hor_speed_m_s;
	float traffic_ver_speed_m_s;
	float traffic_alt_offset_m;
	matrix::Vector3f uav_velocity_enu;
};

LegacyDaaStats calculate_legacy_crosstrack(
	const matrix::Vector2d &uav_lat_lon,
	float uav_alt,
	const matrix::Vector3f &uav_vel_enu,
	const transponder_report_s &report,
	float crosstrack_separation,
	float vertical_separation,
	int collision_time_threshold)
{
	LegacyDaaStats result{};

	float d_hor{0.f};
	float d_vert{0.f};
	get_distance_to_point_global_wgs84(uav_lat_lon(0), uav_lat_lon(1), uav_alt,
					   report.lat, report.lon, report.altitude,
					   &d_hor, &d_vert);

	const float xyz_traffic_speed = sqrtf(report.hor_velocity * report.hor_velocity
					      + report.ver_velocity * report.ver_velocity);
	const float hor_uav_speed = sqrtf(uav_vel_enu(0) * uav_vel_enu(0) + uav_vel_enu(1) * uav_vel_enu(1));
	const float xyz_uav_speed = sqrtf(hor_uav_speed * hor_uav_speed + uav_vel_enu(2) * uav_vel_enu(2));
	const float relative_uav_traffic_speed = xyz_traffic_speed + xyz_uav_speed;

	const float prediction_distance = d_hor + TRAFFIC_TO_UAV_DISTANCE_EXTENSION;
	double end_lat{0.0};
	double end_lon{0.0};
	waypoint_from_heading_and_distance(report.lat, report.lon, report.heading, prediction_distance, &end_lat, &end_lon);

	crosstrack_error_s crosstrack_error{};
	const bool line_distance_valid = !get_distance_to_line(crosstrack_error,
					 uav_lat_lon(0), uav_lat_lon(1),
					 report.lat, report.lon, end_lat, end_lon);
	const bool cs_distance_conflict_threshold = line_distance_valid
			&& !crosstrack_error.past_end
			&& fabsf(crosstrack_error.distance) < crosstrack_separation;

	const float abs_vertical_separation = fabsf(uav_alt - report.altitude);
	const bool vertical_check = abs_vertical_separation < vertical_separation;

	const float d_xyz = sqrtf(d_hor * d_hor + d_vert * d_vert);
	bool collision_time_check = false;
	float time_to_collision = 0.f;

	if (relative_uav_traffic_speed > FLT_EPSILON) {
		time_to_collision = d_xyz / relative_uav_traffic_speed;
		collision_time_check = time_to_collision < collision_time_threshold;
	}

	result.conflict = cs_distance_conflict_threshold && vertical_check && collision_time_check;
	result.aircraft_dist_hor = line_distance_valid ? crosstrack_error.distance : d_hor;
	result.aircraft_dist_vert = abs_vertical_separation;
	result.expected_min_dist_time = time_to_collision;
	return result;
}

transponder_report_s create_transponder_report(
	const matrix::Vector2d &uav_lat_lon,
	float uav_alt,
	const CompatibilityCase &test_case)
{
	transponder_report_s report{};
	report.timestamp = hrt_absolute_time();
	waypoint_from_heading_and_distance(uav_lat_lon(0), uav_lat_lon(1), test_case.traffic_bearing_deg,
					   test_case.traffic_distance_m, &report.lat, &report.lon);
	report.altitude = uav_alt + test_case.traffic_alt_offset_m;
	report.heading = test_case.traffic_heading_deg;
	report.hor_velocity = test_case.traffic_hor_speed_m_s;
	report.ver_velocity = test_case.traffic_ver_speed_m_s;
	report.flags = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_HEADING
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_VELOCITY
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE;
	return report;
}
} // namespace

TEST(DaaCrosstrackCompatibilityTest, MatchesLegacyUpstreamConflictLogic)
{
	param_control_autosave(false);
	param_reset_all();

	const float crosstrack_separation = 500.f;
	const float vertical_separation = 500.f;
	const int32_t collision_time_threshold = 60;

	param_set(param_handle(px4::params::NAV_TRAFF_A_HOR), &crosstrack_separation);
	param_set(param_handle(px4::params::NAV_TRAFF_A_VER), &vertical_separation);
	param_set(param_handle(px4::params::NAV_TRAFF_COLL_T), &collision_time_threshold);

	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	const matrix::Vector2d uav_lat_lon{32.617013, -96.490564};
	const float uav_alt = 1000.f;
	const float uav_heading = 0.f;

	const std::array<CompatibilityCase, 10> cases{{
			{"head_on_conflict", 200.f, 90.f, 270.f, 30.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"high_vertical_sep", 200.f, 90.f, 270.f, 30.f, 0.f, 650.f, {0.f, 0.f, 0.f}},
			{"slow_far_traffic", 2000.f, 90.f, 270.f, 8.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"outside_crosstrack", 700.f, 90.f, 0.f, 30.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"diagonal_conflict", 450.f, 45.f, 225.f, 25.f, 0.f, 100.f, {0.f, 0.f, 0.f}},
			{"moving_uav_conflict", 900.f, 270.f, 90.f, 35.f, 0.f, 0.f, {20.f, 0.f, 0.f}},
			{"descending_traffic", 600.f, 180.f, 0.f, 20.f, -5.f, 200.f, {5.f, 0.f, -2.f}},
			{"moving_away_legacy_match", 150.f, 270.f, 270.f, 25.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"short_crossing_track", 300.f, 0.f, 90.f, 15.f, 0.f, 0.f, {0.f, 5.f, 0.f}},
			{"high_alt_fast_uav", 1200.f, 135.f, 315.f, 40.f, 0.f, -550.f, {25.f, -10.f, 3.f}},
		}};

	for (const CompatibilityCase &test_case : cases) {
		SCOPED_TRACE(test_case.name);

		const transponder_report_s report = create_transponder_report(uav_lat_lon, uav_alt, test_case);
		const LegacyDaaStats legacy = calculate_legacy_crosstrack(uav_lat_lon, uav_alt, test_case.uav_velocity_enu, report,
					      crosstrack_separation, vertical_separation, collision_time_threshold);

		detect_and_avoid_s daa_output{};
		ASSERT_TRUE(adsb_conflict.handle_traffic(uav_lat_lon, uav_alt, uav_heading, test_case.uav_velocity_enu, report, daa_output));

		const uint8_t expected_conflict_level = legacy.conflict ? detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH :
							detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;

		EXPECT_EQ(daa_output.conflict_level, expected_conflict_level);
		EXPECT_NEAR(daa_output.aircraft_dist_hor, legacy.aircraft_dist_hor, 1e-3f);
		EXPECT_NEAR(daa_output.aircraft_dist_vert, legacy.aircraft_dist_vert, 1e-3f);
		EXPECT_NEAR(daa_output.expected_min_dist_time, legacy.expected_min_dist_time, 1e-3f);
	}
}
