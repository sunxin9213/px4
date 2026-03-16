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
#include <math.h>

#include "../AdsbConflict.h"
#include "../crosstrack_based_daa/DaaCrosstrack.h"
#include "DaaF3442.h"


// To run: make tests TESTFILTER=DaaF3442
class DaaF3442Test : public ::testing::Test
{
protected:
	DaaF3442 *daa;

	DaaF3442Test()
	{
		daa = new DaaF3442();
	}

	~DaaF3442Test() override
	{
		delete daa;
	}

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
	}

	void set_f3442_params(const float nmac_radius, const float nmac_height, const float wc_radius, const float wc_height,
			      const int nmac_latency, const int wc_latency)
	{
		param_set(param_handle(px4::params::F34_LVL_CRIT_RAD), &nmac_radius);
		param_set(param_handle(px4::params::F34_LVL_CRIT_HGT), &nmac_height);
		param_set(param_handle(px4::params::F34_LVL_HIGH_RAD), &wc_radius);
		param_set(param_handle(px4::params::F34_LVL_HIGH_HGT), &wc_height);
		param_set(param_handle(px4::params::F34_LVL_MED_TIME), &nmac_latency);
		param_set(param_handle(px4::params::F34_LVL_LOW_TIME), &wc_latency);
	}
};

// Test params setting
TEST_F(DaaF3442Test, rejectInvalidParams)
{
	set_f3442_params(10.f, 10.f, 20.f, 20.f, 5, 5);
	EXPECT_TRUE(daa->try_setting_params());

	set_f3442_params(10.f, -10.f, 20.f, 20.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(-10.f, 10.f, 20.f, 20.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(-10.f, -10.f, 20.f, 20.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(10.f, 10.f, 20.f, -10.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(10.f, 10.f, -10.f, 20.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(10.f, 10.f, -10.f, -10.f, 5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(10.f, 10.f, 20.f, 20.f, -5, 5);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(10.f, 10.f, 20.f, 20.f, 5, -5);
	EXPECT_FALSE(daa->try_setting_params());
}

// Test is_in_bounds method
TEST_F(DaaF3442Test, IsInBounds)
{
	const matrix::Vector2f bounds(10, 10);

	const matrix::Vector2f in_bounds_dst(5, 5);
	EXPECT_TRUE(daa->is_in_bounds(in_bounds_dst, bounds));

	const matrix::Vector2f in_bounds_dst2(10, 10);
	EXPECT_TRUE(daa->is_in_bounds(in_bounds_dst2, bounds));

	const matrix::Vector2f out_of_bounds_dst(15, 15);
	EXPECT_FALSE(daa->is_in_bounds(out_of_bounds_dst, bounds));

	const matrix::Vector2f out_of_bounds_dst2(15, 4);
	EXPECT_FALSE(daa->is_in_bounds(out_of_bounds_dst2, bounds));

	const matrix::Vector2f out_of_bounds_dst3(4, 15);
	EXPECT_FALSE(daa->is_in_bounds(out_of_bounds_dst3, bounds));

	/* Invalid inputs */
	const matrix::Vector2f negative_bounds(-10, -10);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_dst, negative_bounds));

	const matrix::Vector2f negative_bounds_2(-10, 10);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_dst, negative_bounds_2));

	const matrix::Vector2f negative_bounds_3(10, -10);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_dst, negative_bounds_3));

	const matrix::Vector2f in_bounds_negative_dst(-5, -5);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_negative_dst, bounds));

	const matrix::Vector2f in_bounds_negative_dst_2(-5, 5);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_negative_dst_2, bounds));

	const matrix::Vector2f in_bounds_negative_dst_3(5, -5);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_negative_dst_3, bounds));

	const matrix::Vector2f in_bounds_negative_dst_4(5, NAN);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_negative_dst_4, bounds));

	const matrix::Vector2f in_bounds_negative_dst_5(NAN, 5);
	EXPECT_FALSE(daa->is_in_bounds(in_bounds_negative_dst_5, bounds));
}

// Test calculate_aircraft_conflict_volume method
TEST_F(DaaF3442Test, CalculateAircraftConflictVolume)
{

	const matrix::Vector2f base_bounds(10, 20);

	/* Nominal conditions */
	const matrix::Vector2f velocity(2, 4);
	const float latency = 5;
	matrix::Vector2f augmented_bounds;
	daa->calculate_aircraft_conflict_volume(base_bounds, velocity, latency, augmented_bounds);
	EXPECT_EQ(augmented_bounds(0), 20); // 10 + 2*5 = 20
	EXPECT_EQ(augmented_bounds(1), 40); // 20 + 4*5 = 40

	/* Negative velocity */
	const matrix::Vector2f negative_velocity(-2, -4);
	matrix::Vector2f aug_bounds_negative_vel;
	daa->calculate_aircraft_conflict_volume(base_bounds, negative_velocity, latency, aug_bounds_negative_vel);
	EXPECT_EQ(aug_bounds_negative_vel(0), 20); // 10 + 2*5 = 20
	EXPECT_EQ(aug_bounds_negative_vel(1), 40); // 20 + 4*5 = 40

	/* Negative latency */
	const float negative_latency = -5;
	matrix::Vector2f aug_bounds_negative_latency;
	daa->calculate_aircraft_conflict_volume(base_bounds, velocity, negative_latency, aug_bounds_negative_latency);
	EXPECT_EQ(aug_bounds_negative_latency(0), 20); // 10 + 2*5 = 20
	EXPECT_EQ(aug_bounds_negative_latency(1), 40); // 20 + 4*5 = 40

}

// Test calculate_augmented_boundaries method
TEST_F(DaaF3442Test, CalculateAugmentedBoundaries)
{

	const matrix::Vector2f base_bounds(10, 20);
	const matrix::Vector2f uav_vel_hor_vert(2, 4);
	const matrix::Vector2f traffic_vel(8, 10);
	const float latency = 3;

	matrix::Vector2f augmented_bounds;
	daa->calculate_augmented_boundaries(base_bounds, uav_vel_hor_vert, traffic_vel, latency, augmented_bounds);

	// augmented_bounds = (base_bounds + uav_vel * latency) + (base_bounds + traff_vel * latency)
	EXPECT_EQ(augmented_bounds(0), 50); // 10 + 2*3 + 10 + 8 * 3 = 50
	EXPECT_EQ(augmented_bounds(1), 82); // 20 + 4*3 + 20 + 10 * 3 = 82
}

// Test calculate_conflict_type method
TEST_F(DaaF3442Test, CalculateConflictType)
{

	const matrix::Vector2f nmac_bounds{20, 10};
	const matrix::Vector2f wc_bounds{100, 50};
	const int nmac_latency{30};
	const int wc_latency{40};

	set_f3442_params(nmac_bounds(0), nmac_bounds(1), wc_bounds(0), wc_bounds(1), nmac_latency, wc_latency);
	ASSERT_TRUE(daa->try_setting_params());

	const matrix::Vector2f distance(100, 100);
	const matrix::Vector2f uav_vel_hor_vert(10, 2);
	const matrix::Vector2f traffic_vel(5, 4);

	/* Bounds: Note that the uav and the traffic both have their respective volumes. Breach if the distance < sum of volumes.
		NMAC bounds: (40, 20) --> (2*20, 2*10)
		WC bounds: (200, 100) --> (2*100, 2*50)
		Augmented NMAC: (490, 170) --> (2*20 + 10*30 + 5 * 30 = 490, 2*10 + 2*30 + 3*30 = 170)
		Augmented WC: (800, 300) --> (2*100 + 10*40 + 5*40 = 800, 2*50 + 2*40 + 3*40 = 300)
	*/

	/* NMAC breach: (40, 20)*/
	matrix::Vector2f nmac_breach_distance{39, 19};
	EXPECT_TRUE(daa->calculate_conflict_type(nmac_breach_distance, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::NMAC);

	/* WC breach: (200, 100)*/
	matrix::Vector2f wc_breach_distance{199, 99};
	EXPECT_TRUE(daa->calculate_conflict_type(wc_breach_distance, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::WC);

	matrix::Vector2f wc_breach_distance_2{41, 9}; // Breach NMAC vertically but not horizontally. Fully breach WC
	EXPECT_TRUE(daa->calculate_conflict_type(wc_breach_distance_2, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::WC);

	matrix::Vector2f wc_breach_distance_3{10, 21}; // Breach NMAC horizontally but not vertically. Fully breach WC
	EXPECT_TRUE(daa->calculate_conflict_type(wc_breach_distance_3, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::WC);

	/* Augmented NMAC breach: (490, 170) */
	matrix::Vector2f aug_nmac_breach_distance{489, 169};
	EXPECT_TRUE(daa->calculate_conflict_type(aug_nmac_breach_distance, uav_vel_hor_vert,
			traffic_vel) == CONFLICT_TYPE::AUG_NMAC);

	/* Augmented WC breach: (800, 300) */
	matrix::Vector2f aug_wc_breach_distance{799, 299};
	EXPECT_TRUE(daa->calculate_conflict_type(aug_wc_breach_distance, uav_vel_hor_vert,
			traffic_vel) == CONFLICT_TYPE::AUG_WC);

	/* No conflict, no breach */
	matrix::Vector2f no_breach_distance{801, 301};
	EXPECT_TRUE(daa->calculate_conflict_type(no_breach_distance, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::NONE);

	/* No conflict, horizontal breach */
	matrix::Vector2f no_breach_distance_2{10, 375298};
	EXPECT_TRUE(daa->calculate_conflict_type(no_breach_distance_2, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::NONE);

	/* No conflict, vertical breach */
	matrix::Vector2f no_breach_distance_3{160000, 10};
	EXPECT_TRUE(daa->calculate_conflict_type(no_breach_distance_3, uav_vel_hor_vert, traffic_vel) == CONFLICT_TYPE::NONE);

}

TEST_F(DaaF3442Test, RejectsNonHierarchicalBounds)
{
	set_f3442_params(20.f, 10.f, 19.f, 10.f, 30, 30);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(20.f, 10.f, 20.f, 9.f, 30, 30);
	EXPECT_FALSE(daa->try_setting_params());

	set_f3442_params(200.f, 100.f, 100.f, 50.f, 30, 30);
	EXPECT_FALSE(daa->try_setting_params());
}

TEST(DaaLibraryTest, AdsbConflictRejectsInvalidUavCoordinates)
{
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));

	detect_and_avoid_s daa_output{};
	transponder_report_s transponder_report{};
	transponder_report.lat = 46.52342;
	transponder_report.lon = 6.524234;
	transponder_report.altitude = 400.f;
	transponder_report.heading = 0.f;
	transponder_report.hor_velocity = 10.f;
	transponder_report.ver_velocity = 0.f;

	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(NAN, 6.524234), 400.f, 0.f,
			matrix::Vector3f(0.f, 0.f, 0.f), transponder_report, daa_output));
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(46.52342, NAN), 400.f, 0.f,
			matrix::Vector3f(0.f, 0.f, 0.f), transponder_report, daa_output));
}

TEST(DaaLibraryTest, DaaCrosstrackRejectsNonFiniteParams)
{
	DaaCrosstrack daa_crosstrack;

	EXPECT_FALSE(daa_crosstrack.try_setting_crosstrack_separation(NAN));
	EXPECT_FALSE(daa_crosstrack.try_setting_crosstrack_separation(INFINITY));
	EXPECT_FALSE(daa_crosstrack.try_setting_vertical_separation(NAN));
	EXPECT_FALSE(daa_crosstrack.try_setting_vertical_separation(INFINITY));
	EXPECT_FALSE(daa_crosstrack.try_setting_collision_time_threshold(NAN));
	EXPECT_FALSE(daa_crosstrack.try_setting_collision_time_threshold(INFINITY));
}

TEST(DaaLibraryTest, AdsbConflictRejectsNonFiniteCrosstrackHeadings)
{
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));

	detect_and_avoid_s daa_output{};
	transponder_report_s transponder_report{};
	transponder_report.lat = 46.52342;
	transponder_report.lon = 6.524234;
	transponder_report.altitude = 400.f;
	transponder_report.heading = NAN;
	transponder_report.hor_velocity = 10.f;
	transponder_report.ver_velocity = 0.f;

	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(46.52342, 6.524234), 400.f, 0.f,
			matrix::Vector3f(0.f, 0.f, 0.f), transponder_report, daa_output));

	transponder_report.heading = 0.f;
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(46.52342, 6.524234), 400.f, NAN,
			matrix::Vector3f(0.f, 0.f, 0.f), transponder_report, daa_output));
}
