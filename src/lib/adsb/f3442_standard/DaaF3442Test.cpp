/****************************************************************************
 *
 *   Copyright (C) 2024 PX4 Development Team. All rights reserved.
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

#include <parameters/param.h>

#include <array>
#include <cmath>
#include <limits>

#include "DaaF3442.h"


// To run: make tests TESTFILTER=DaaF3442
class DaaF3442Test : public ::testing::Test
{
protected:
	DaaF3442 daa;

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
	}

	void set_f3442_params(float nmac_radius, float nmac_height, float wc_radius, float wc_height,
			      int nmac_latency_s, int wc_latency_s)
	{
		param_set(param_handle(px4::params::F34_LVL_CRIT_RAD), &nmac_radius);
		param_set(param_handle(px4::params::F34_LVL_CRIT_HGT), &nmac_height);
		param_set(param_handle(px4::params::F34_LVL_HIGH_RAD), &wc_radius);
		param_set(param_handle(px4::params::F34_LVL_HIGH_HGT), &wc_height);
		param_set(param_handle(px4::params::F34_LVL_MED_TIME), &nmac_latency_s);
		param_set(param_handle(px4::params::F34_LVL_LOW_TIME), &wc_latency_s);
	}
};

// WHY: Bad F3442 tuning silently changes conflict severity, so invalid runtime parameters must be rejected.
// WHAT: Exercise representative valid, negative, and non-finite parameter sets and verify `try_setting_params()` only accepts the safe configuration.
TEST_F(DaaF3442Test, RejectsNegativeAndNonFiniteParams)
{
	// GIVEN: Representative valid, negative, and non-finite F3442 parameter sets.
	struct ParamCase {
		float nmac_radius;
		float nmac_height;
		float wc_radius;
		float wc_height;
		int nmac_latency_s;
		int wc_latency_s;
		bool expected_result;
	};

	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();

	const std::array<ParamCase, 10> cases{{
			{10.f, 10.f, 20.f, 20.f, 5, 5, true},
			{-10.f, 10.f, 20.f, 20.f, 5, 5, false},
			{10.f, -10.f, 20.f, 20.f, 5, 5, false},
			{10.f, 10.f, -10.f, 20.f, 5, 5, false},
			{10.f, 10.f, 20.f, -10.f, 5, 5, false},
			{nan, 10.f, 20.f, 20.f, 5, 5, false},
			{10.f, inf, 20.f, 20.f, 5, 5, false},
			{10.f, 10.f, nan, 20.f, 5, 5, false},
			{10.f, 10.f, 20.f, inf, 5, 5, false},
			{10.f, 10.f, 20.f, 20.f, -5, 5, false},
		}};

	// WHEN: Each parameter set is loaded into the DAA object.
	for (size_t i = 0; i < cases.size(); ++i) {
		const ParamCase &test_case = cases[i];
		SCOPED_TRACE(i);

		set_f3442_params(test_case.nmac_radius, test_case.nmac_height, test_case.wc_radius, test_case.wc_height,
				 test_case.nmac_latency_s, test_case.wc_latency_s);
		EXPECT_EQ(daa.try_setting_params(), test_case.expected_result);
	}

	// THEN: Invalid latency values are also rejected when exercised independently.
	set_f3442_params(10.f, 10.f, 20.f, 20.f, 5, -5);
	EXPECT_FALSE(daa.try_setting_params());
}

// WHY: The conflict volumes must remain hierarchical, otherwise a lower-severity zone can become smaller than a higher-severity one.
// WHAT: Configure weaker outer bounds than inner bounds and verify F3442 rejects each non-hierarchical configuration.
TEST_F(DaaF3442Test, RejectsNonHierarchicalBounds)
{
	// GIVEN: Parameter sets where an outer protection volume is not larger than the inner one.
	// WHEN: The hierarchy is validated.
	set_f3442_params(20.f, 10.f, 19.f, 10.f, 30, 30);
	EXPECT_FALSE(daa.try_setting_params());

	set_f3442_params(20.f, 10.f, 20.f, 9.f, 30, 30);
	EXPECT_FALSE(daa.try_setting_params());

	set_f3442_params(200.f, 100.f, 100.f, 50.f, 30, 30);

	// THEN: F3442 rejects every non-hierarchical configuration.
	EXPECT_FALSE(daa.try_setting_params());
}

// WHY: `is_in_bounds()` is the base primitive for every F3442 zone comparison.
// WHAT: Check inclusive bounds handling and confirm invalid negative or non-finite inputs fail closed.
TEST_F(DaaF3442Test, IsInBoundsRejectsInvalidInputs)
{
	// GIVEN: A symmetric bound and representative in-range, out-of-range, and invalid inputs.
	const matrix::Vector2f bounds(10.f, 10.f);

	// WHEN: The boundary check is evaluated across those inputs.
	EXPECT_TRUE(daa.is_in_bounds(matrix::Vector2f(5.f, 5.f), bounds));
	EXPECT_TRUE(daa.is_in_bounds(matrix::Vector2f(10.f, 10.f), bounds));
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(15.f, 15.f), bounds));
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(15.f, 4.f), bounds));
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(4.f, 15.f), bounds));
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(5.f, 5.f), matrix::Vector2f(-10.f, 10.f)));
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(-5.f, 5.f), bounds));

	// THEN: Invalid magnitudes and non-finite values fail closed.
	EXPECT_FALSE(daa.is_in_bounds(matrix::Vector2f(5.f, NAN), bounds));
}

// WHY: Augmented F3442 volumes are based on absolute speed and latency, so sign errors would shrink predicted conflict regions.
// WHAT: Feed negative velocities and latency into `calculate_aircraft_conflict_volume()` and verify it still expands the volume by absolute magnitude.
TEST_F(DaaF3442Test, CalculateAircraftConflictVolumeUsesAbsoluteInputs)
{
	// GIVEN: A base volume, signed velocity components, and a negative latency value.
	const matrix::Vector2f base_bounds(10.f, 20.f);
	const matrix::Vector2f velocity(-2.f, 4.f);
	const float latency_s = -5.f;

	// WHEN: The traffic conflict volume is augmented.
	matrix::Vector2f augmented_bounds;
	daa.calculate_aircraft_conflict_volume(base_bounds, velocity, latency_s, augmented_bounds);

	// THEN: The augmentation uses absolute magnitudes for both velocity and latency.
	EXPECT_FLOAT_EQ(augmented_bounds(0), 20.f);
	EXPECT_FLOAT_EQ(augmented_bounds(1), 40.f);
}

// WHY: F3442 augmented boundaries model both aircraft volumes and must include motion from each side.
// WHAT: Expand a shared base boundary with different ownship and traffic velocities and verify the resulting component-wise sum.
TEST_F(DaaF3442Test, CalculateAugmentedBoundariesAddsBothAircraftVolumes)
{
	// GIVEN: A shared base volume and distinct ownship and traffic velocities.
	const matrix::Vector2f base_bounds(10.f, 20.f);
	const matrix::Vector2f uav_velocity(2.f, 4.f);
	const matrix::Vector2f traffic_velocity(8.f, 10.f);

	// WHEN: The augmented F3442 boundaries are calculated.
	matrix::Vector2f augmented_bounds;
	daa.calculate_augmented_boundaries(base_bounds, uav_velocity, traffic_velocity, 3.f, augmented_bounds);

	// THEN: The final volume includes motion from both aircraft.
	EXPECT_FLOAT_EQ(augmented_bounds(0), 50.f);
	EXPECT_FLOAT_EQ(augmented_bounds(1), 82.f);
}

// WHY: The public conflict-level mapping is what the rest of the system consumes, so enum ordering changes would be a regression.
// WHAT: Map every internal `CONFLICT_TYPE` to a published DAA level and verify the resulting severity stays stable.
TEST_F(DaaF3442Test, MapsConflictTypesToPublishedLevels)
{
	// GIVEN: Every internal F3442 conflict type.
	// WHEN: Each type is mapped to the public DAA enum.
	EXPECT_EQ(daa.get_daa_conflict_level(CONFLICT_TYPE::NONE), detect_and_avoid_s::DAA_CONFLICT_LVL_NONE);
	EXPECT_EQ(daa.get_daa_conflict_level(CONFLICT_TYPE::AUG_WC), detect_and_avoid_s::DAA_CONFLICT_LVL_LOW);
	EXPECT_EQ(daa.get_daa_conflict_level(CONFLICT_TYPE::AUG_NMAC), detect_and_avoid_s::DAA_CONFLICT_LVL_MEDIUM);
	EXPECT_EQ(daa.get_daa_conflict_level(CONFLICT_TYPE::WC), detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH);

	// THEN: The published severity ordering remains stable.
	EXPECT_EQ(daa.get_daa_conflict_level(CONFLICT_TYPE::NMAC), detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL);
}

// WHY: F3442 severity depends on the first breached zone in priority order.
// WHAT: Configure representative bounds, probe each zone boundary, and verify `calculate_conflict_type()` returns the expected highest-priority breach.
TEST_F(DaaF3442Test, CalculateConflictTypeRespectsPriorityOrder)
{
	// GIVEN: Valid F3442 parameters and representative distances for each breach tier.
	set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
	ASSERT_TRUE(daa.try_setting_params());

	const matrix::Vector2f uav_velocity(10.f, 2.f);
	const matrix::Vector2f traffic_velocity(5.f, 4.f);

	// WHEN: The same velocity pair is evaluated against progressively weaker breaches.
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(39.f, 19.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::NMAC);
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(199.f, 99.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::WC);
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(489.f, 169.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::AUG_NMAC);
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(799.f, 299.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::AUG_WC);
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(801.f, 301.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::NONE);
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(10.f, 375298.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::NONE);

	// THEN: The first breached zone in priority order determines the final conflict type.
	EXPECT_EQ(daa.calculate_conflict_type(matrix::Vector2f(160000.f, 10.f), uav_velocity, traffic_velocity), CONFLICT_TYPE::NONE);
}

// WHY: `calculate_daa_stats()` is the public F3442 entry point and must preserve both measured geometry and derived severity.
// WHAT: Run one near-collision and one no-conflict geometry through the full method and verify distance reporting, zero prediction time, and final level.
TEST_F(DaaF3442Test, CalculateDaaStatsReportsExpectedGeometryAndLevel)
{
	// GIVEN: Valid F3442 parameters and one near-conflict plus one clear encounter geometry.
	set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
	ASSERT_TRUE(daa.try_setting_params());

	const aircraft_state_s uav_state{
		matrix::Vector2d(46.52342, 6.524234),
		400.f,
		matrix::Vector2f(10.f, 2.f),
		0.f
	};

	aircraft_state_s traffic_state{};
	double traffic_lat{0.0};
	double traffic_lon{0.0};
	waypoint_from_heading_and_distance(uav_state.lat_lon(0), uav_state.lat_lon(1), 90.f, 39.f, &traffic_lat, &traffic_lon);
	traffic_state.lat_lon = matrix::Vector2d(traffic_lat, traffic_lon);
	traffic_state.altitude = 409.f;
	traffic_state.hor_vert_velocity = matrix::Vector2f(5.f, 4.f);
	traffic_state.heading = 180.f;

	// WHEN: The near-conflict geometry is evaluated through the public stats API.
	daa_stats_s daa_stats{};
	EXPECT_EQ(daa.calculate_daa_stats(uav_state, traffic_state, daa_stats), detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL);
	EXPECT_NEAR(daa_stats.aircraft_dist_hor, 39.f, 0.5f);
	EXPECT_NEAR(daa_stats.aircraft_dist_vert, 9.f, 0.1f);
	EXPECT_FLOAT_EQ(daa_stats.expected_min_dist_time_sec, 0.f);

	// WHEN: The traffic is moved well outside every protection volume.
	waypoint_from_heading_and_distance(uav_state.lat_lon(0), uav_state.lat_lon(1), 90.f, 900.f, &traffic_lat, &traffic_lon);
	traffic_state.lat_lon = matrix::Vector2d(traffic_lat, traffic_lon);
	traffic_state.altitude = 800.f;

	// THEN: The API reports no conflict while preserving the measured separation.
	EXPECT_EQ(daa.calculate_daa_stats(uav_state, traffic_state, daa_stats), detect_and_avoid_s::DAA_CONFLICT_LVL_NONE);
	EXPECT_NEAR(daa_stats.aircraft_dist_hor, 900.f, 0.5f);
	EXPECT_NEAR(daa_stats.aircraft_dist_vert, 400.f, 0.1f);
	EXPECT_FLOAT_EQ(daa_stats.expected_min_dist_time_sec, 0.f);
}
