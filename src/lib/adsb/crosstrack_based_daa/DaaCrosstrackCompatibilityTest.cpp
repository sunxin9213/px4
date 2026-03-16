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
#include "DaaCrosstrack.h"

#include <parameters/param.h>

#include <array>
#include <cfloat>
#include <cmath>
#include <limits>

namespace
{
const matrix::Vector2d kUavLatLon{32.617013, -96.490564};
constexpr float kUavAlt{1000.f};

void set_crosstrack_params(float horizontal_separation_m, float vertical_separation_m, int collision_time_s)
{
	param_set(param_handle(px4::params::NAV_TRAFF_A_HOR), &horizontal_separation_m);
	param_set(param_handle(px4::params::NAV_TRAFF_A_VER), &vertical_separation_m);
	param_set(param_handle(px4::params::NAV_TRAFF_COLL_T), &collision_time_s);
}

aircraft_state_s create_aircraft_state(const matrix::Vector2d &reference_lat_lon, float reference_altitude,
				       float distance_m, float bearing_deg, float altitude_offset_m, float heading_deg,
				       const matrix::Vector2f &hor_vert_velocity)
{
	double lat{0.0};
	double lon{0.0};
	waypoint_from_heading_and_distance(reference_lat_lon(0), reference_lat_lon(1), bearing_deg, distance_m, &lat, &lon);

	return aircraft_state_s{
		matrix::Vector2d(lat, lon),
		reference_altitude + altitude_offset_m,
		hor_vert_velocity,
		heading_deg
	};
}

transponder_report_s create_transponder_report(float distance_m, float bearing_deg, float heading_deg,
		float hor_speed_m_s, float ver_speed_m_s, float altitude_offset_m)
{
	transponder_report_s report{};
	report.timestamp = hrt_absolute_time();
	waypoint_from_heading_and_distance(kUavLatLon(0), kUavLatLon(1), bearing_deg, distance_m, &report.lat, &report.lon);
	report.altitude = kUavAlt + altitude_offset_m;
	report.heading = heading_deg;
	report.hor_velocity = hor_speed_m_s;
	report.ver_velocity = ver_speed_m_s;
	report.flags = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_HEADING
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_VELOCITY
		       | transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE;
	return report;
}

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
	const bool crosstrack_check = line_distance_valid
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

	result.conflict = crosstrack_check && vertical_check && collision_time_check;
	result.aircraft_dist_hor = line_distance_valid ? crosstrack_error.distance : d_hor;
	result.aircraft_dist_vert = abs_vertical_separation;
	result.expected_min_dist_time = time_to_collision;
	return result;
}
} // namespace

class DaaCrosstrackTest : public ::testing::Test
{
protected:
	DaaCrosstrack daa;

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
		set_crosstrack_params(500.f, 500.f, 60);
	}
};

// WHY: Crosstrack parameters directly control the conflict gate, so invalid runtime values must be rejected immediately.
// WHAT: Exercise each public parameter setter with NaN and Inf inputs and verify the object fails closed.
TEST_F(DaaCrosstrackTest, RejectsNonFiniteParams)
{
	// GIVEN: Non-finite values for every public crosstrack tuning input.
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();

	// WHEN: Each setter is asked to accept NaN or Inf.
	EXPECT_FALSE(daa.try_setting_crosstrack_separation(nan));
	EXPECT_FALSE(daa.try_setting_crosstrack_separation(inf));
	EXPECT_FALSE(daa.try_setting_vertical_separation(nan));
	EXPECT_FALSE(daa.try_setting_vertical_separation(inf));
	EXPECT_FALSE(daa.try_setting_collision_time_threshold(nan));

	// THEN: The crosstrack object rejects all non-finite runtime parameters.
	EXPECT_FALSE(daa.try_setting_collision_time_threshold(inf));
}

// WHY: The crosstrack solver relies on a finite traffic heading to build the predicted path line.
// WHAT: Pass a NaN traffic heading directly into `calculate_daa_stats()` and verify it returns no conflict with cleared output stats.
TEST_F(DaaCrosstrackTest, InvalidTrafficHeadingReturnsNoConflict)
{
	// GIVEN: Valid crosstrack parameters and a traffic encounter with a NaN heading.
	ASSERT_TRUE(daa.try_setting_params());

	const aircraft_state_s uav_state{
		kUavLatLon,
		kUavAlt,
		matrix::Vector2f(0.f, 0.f),
		0.f
	};
	aircraft_state_s traffic_state = create_aircraft_state(kUavLatLon, kUavAlt, 200.f, 90.f, 0.f,
					 std::numeric_limits<float>::quiet_NaN(), matrix::Vector2f(30.f, 0.f));

	// WHEN: The crosstrack implementation evaluates that encounter.
	daa_stats_s daa_stats{};
	EXPECT_EQ(daa.calculate_daa_stats(uav_state, traffic_state, daa_stats), detect_and_avoid_s::DAA_CONFLICT_LVL_NONE);

	// THEN: It fails closed and clears all reported stats.
	EXPECT_FLOAT_EQ(daa_stats.aircraft_dist_hor, 0.f);
	EXPECT_FLOAT_EQ(daa_stats.aircraft_dist_vert, 0.f);
	EXPECT_FLOAT_EQ(daa_stats.expected_min_dist_time_sec, 0.f);
}

// WHY: A representative approaching encounter should trigger the crosstrack gates without requiring the test to duplicate the full line-distance math.
// WHAT: Run one conflict scenario through `calculate_daa_stats()` and verify severity plus bounded cross-track, vertical, and timing outputs.
TEST_F(DaaCrosstrackTest, DetectsApproachingConflictAndReportsExpectedStats)
{
	// GIVEN: Valid crosstrack parameters and an approaching head-on encounter.
	ASSERT_TRUE(daa.try_setting_params());

	const aircraft_state_s uav_state{
		kUavLatLon,
		kUavAlt,
		matrix::Vector2f(0.f, 0.f),
		0.f
	};
	const aircraft_state_s traffic_state = create_aircraft_state(kUavLatLon, kUavAlt, 200.f, 90.f, 0.f,
					       270.f, matrix::Vector2f(30.f, 0.f));

	// WHEN: The crosstrack implementation evaluates the encounter.
	daa_stats_s daa_stats{};
	EXPECT_EQ(daa.calculate_daa_stats(uav_state, traffic_state, daa_stats), detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH);

	// THEN: It reports a high conflict with the expected cross-track, vertical, and timing outputs.
	EXPECT_LT(fabsf(daa_stats.aircraft_dist_hor), 500.f);
	EXPECT_NEAR(daa_stats.aircraft_dist_vert, 0.f, 0.1f);
	EXPECT_NEAR(daa_stats.expected_min_dist_time_sec, 200.f / 30.f, 0.1f);
}

// WHY: Upstream review is easier when behavior tests cover the core algorithm and a smaller compatibility test only guards legacy observable behavior.
// WHAT: Replay a focused set of representative legacy scenarios through `AdsbConflict` in crosstrack mode and compare the published outputs against the frozen legacy oracle.
TEST(DaaCrosstrackCompatibilityTest, MatchesLegacyUpstreamConflictLogic)
{
	// GIVEN: Crosstrack mode configured to match the frozen upstream legacy behavior.
	param_control_autosave(false);
	param_reset_all();

	const float crosstrack_separation = 500.f;
	const float vertical_separation = 500.f;
	const int32_t collision_time_threshold = 60;

	set_crosstrack_params(crosstrack_separation, vertical_separation, collision_time_threshold);

	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	const float uav_heading = 0.f;

	const std::array<CompatibilityCase, 6> cases{{
			{"head_on_conflict", 200.f, 90.f, 270.f, 30.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"vertical_separation_blocks_conflict", 200.f, 90.f, 270.f, 30.f, 0.f, 650.f, {0.f, 0.f, 0.f}},
			{"collision_time_threshold_blocks_conflict", 2000.f, 90.f, 270.f, 8.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"lateral_miss_blocks_conflict", 700.f, 90.f, 0.f, 30.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
			{"moving_uav_conflict", 900.f, 270.f, 90.f, 35.f, 0.f, 0.f, {20.f, 0.f, 0.f}},
			{"zero_relative_speed_no_conflict", 200.f, 90.f, 270.f, 0.f, 0.f, 0.f, {0.f, 0.f, 0.f}},
		}};

	// WHEN: Each representative scenario is replayed through both the legacy oracle and the wrapper.
	for (const CompatibilityCase &test_case : cases) {
		SCOPED_TRACE(test_case.name);

		const transponder_report_s report = create_transponder_report(test_case.traffic_distance_m, test_case.traffic_bearing_deg,
						    test_case.traffic_heading_deg, test_case.traffic_hor_speed_m_s,
						    test_case.traffic_ver_speed_m_s, test_case.traffic_alt_offset_m);
		const LegacyDaaStats legacy = calculate_legacy_crosstrack(kUavLatLon, kUavAlt, test_case.uav_velocity_enu, report,
					      crosstrack_separation, vertical_separation, collision_time_threshold);

		detect_and_avoid_s daa_output{};
		ASSERT_TRUE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, uav_heading, test_case.uav_velocity_enu, report, daa_output));

		const uint8_t expected_conflict_level = legacy.conflict ? detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH :
							detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;

		// THEN: The published severity and stats remain compatible with the legacy implementation.
		EXPECT_EQ(daa_output.conflict_level, expected_conflict_level);
		EXPECT_NEAR(daa_output.aircraft_dist_hor, legacy.aircraft_dist_hor, 1e-3f);
		EXPECT_NEAR(daa_output.aircraft_dist_vert, legacy.aircraft_dist_vert, 1e-3f);
		EXPECT_NEAR(daa_output.expected_min_dist_time, legacy.expected_min_dist_time, 1e-3f);
	}
}
