#include <gtest/gtest.h>

#include "AdsbConflict.h"

#include <parameters/param.h>

#include <cmath>
#include <limits>

struct RelativeTrafficScenario {
	float distance_m;
	float bearing_deg;
	float altitude_offset_m;
	float heading_deg;
	float hor_speed_m_s;
	float ver_speed_m_s;
};

class AdsbConflictTest : public ::testing::Test
{
protected:
	const matrix::Vector2d uav_lat_lon_{32.617013, -96.490564};
	const float uav_alt_{1000.f};
	const float uav_heading_{0.f};
	const matrix::Vector3f stationary_uav_vel_{0.f, 0.f, 0.f};

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
		set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
		set_crosstrack_params(500.f, 500.f, 60);
	}

	void set_f3442_params(float nmac_radius, float nmac_height, float wc_radius,
			      float wc_height, int nmac_latency_s, int wc_latency_s)
	{
		param_set(param_handle(px4::params::F34_LVL_CRIT_RAD), &nmac_radius);
		param_set(param_handle(px4::params::F34_LVL_CRIT_HGT), &nmac_height);
		param_set(param_handle(px4::params::F34_LVL_HIGH_RAD), &wc_radius);
		param_set(param_handle(px4::params::F34_LVL_HIGH_HGT), &wc_height);
		param_set(param_handle(px4::params::F34_LVL_MED_TIME), &nmac_latency_s);
		param_set(param_handle(px4::params::F34_LVL_LOW_TIME), &wc_latency_s);
	}

	void set_crosstrack_params(float horizontal_separation_m,
				   float vertical_separation_m, int collision_time_s)
	{
		param_set(param_handle(px4::params::NAV_TRAFF_A_HOR), &horizontal_separation_m);
		param_set(param_handle(px4::params::NAV_TRAFF_A_VER), &vertical_separation_m);
		param_set(param_handle(px4::params::NAV_TRAFF_COLL_T), &collision_time_s);
	}

	/**
	 * @brief Build a traffic report from a relative encounter with the fixed
	 * ownship state used by these tests.
	 */
	transponder_report_s create_relative_report(const RelativeTrafficScenario &scenario)
	{
		transponder_report_s report{};
		report.timestamp = hrt_absolute_time();
		waypoint_from_heading_and_distance(uav_lat_lon_(0), uav_lat_lon_(1),
						   scenario.bearing_deg, scenario.distance_m, &report.lat, &report.lon);
		report.altitude = uav_alt_ + scenario.altitude_offset_m;
		report.heading = scenario.heading_deg;
		report.hor_velocity = scenario.hor_speed_m_s;
		report.ver_velocity = scenario.ver_speed_m_s;
		return report;
	}
};

// WHY: Standard selection is the top-level safety switch for the ADS-B conflict library.
// WHAT: Accept the supported standards and reject an unknown value before any conflict calculations run.
TEST_F(AdsbConflictTest, RejectsUnknownDaaStandard)
{
	// GIVEN: A fresh ADS-B conflict wrapper before any standard is selected.
	AdsbConflict adsb_conflict;

	// WHEN: The caller selects each supported standard and then an unknown one.
	// THEN: Only the supported standards are accepted.
	EXPECT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	EXPECT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	EXPECT_FALSE(adsb_conflict.try_setting_DAA_standard(99));
}

// WHY: The library normalizes raw transponder and ownship data before delegating to a DAA standard.
// WHAT: Convert representative traffic and ownship inputs and verify the packed
// aircraft state matches the expected geometry and speed conventions.
TEST_F(AdsbConflictTest, ConvertsTrafficAndOwnshipState)
{
	// GIVEN: Representative traffic and ownship inputs in their raw public formats.
	AdsbConflict adsb_conflict;

	transponder_report_s report{};
	report.lat = 46.52342;
	report.lon = 6.524234;
	report.altitude = 432.1f;
	report.heading = 87.f;
	report.hor_velocity = 23.f;
	report.ver_velocity = -4.f;

	// WHEN: The wrapper converts the traffic report into its normalized aircraft state.
	aircraft_state_s traffic_state{};
	adsb_conflict.transponder_report_to_aircraft_state(report, traffic_state);

	// THEN: The traffic geometry and velocity fields are preserved exactly.
	EXPECT_DOUBLE_EQ(traffic_state.lat_lon(0), report.lat);
	EXPECT_DOUBLE_EQ(traffic_state.lat_lon(1), report.lon);
	EXPECT_FLOAT_EQ(traffic_state.altitude, report.altitude);
	EXPECT_FLOAT_EQ(traffic_state.heading, report.heading);
	EXPECT_FLOAT_EQ(traffic_state.hor_vert_velocity(0), report.hor_velocity);
	EXPECT_FLOAT_EQ(traffic_state.hor_vert_velocity(1), report.ver_velocity);

	// WHEN: Ownship state is converted from local velocity components.
	const matrix::Vector2d uav_lat_lon{46.6, 6.6};
	constexpr float vertical_vel = -2.f;
	const matrix::Vector3f uav_vel{3.f, 4.f, vertical_vel};
	const float hor_speed = sqrtf(uav_vel(0) * uav_vel(0) + uav_vel(1) * uav_vel(1));
	constexpr float uav_alt = 500.f;
	constexpr float uav_heading = 135.f;
	aircraft_state_s uav_state{};
	adsb_conflict.uav_state_to_aircraft_state(uav_lat_lon, uav_alt, uav_heading, uav_vel, uav_state);

	// THEN: Horizontal and vertical speeds are packed as magnitude
	EXPECT_DOUBLE_EQ(uav_state.lat_lon(0), uav_lat_lon(0));
	EXPECT_DOUBLE_EQ(uav_state.lat_lon(1), uav_lat_lon(1));
	EXPECT_FLOAT_EQ(uav_state.altitude, uav_alt);
	EXPECT_FLOAT_EQ(uav_state.heading, uav_heading);
	EXPECT_FLOAT_EQ(uav_state.hor_vert_velocity(0), hor_speed);
	EXPECT_FLOAT_EQ(uav_state.hor_vert_velocity(1), fabsf(vertical_vel));
}

// WHY: Input validation must fail closed so NaNs and infinities never reach the conflict algorithms.
// WHAT: Feed non-finite coordinates and velocities into `handle_traffic()` and verify the library rejects them.
TEST_F(AdsbConflictTest, RejectsNonFiniteCoordinatesAndVelocities)
{
	// GIVEN: F3442 mode with an otherwise valid traffic encounter.
	AdsbConflict adsb_conflict;
	const RelativeTrafficScenario valid_traffic{200.f, 90.f, 0.f, uav_heading_, 30.f, 0.f};
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));

	detect_and_avoid_s daa_output{};
	transponder_report_s report = create_relative_report(valid_traffic);
	const float nan = std::numeric_limits<float>::quiet_NaN();
	const float inf = std::numeric_limits<float>::infinity();

	// WHEN: Any ownship coordinate becomes non-finite.
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(nan, uav_lat_lon_(1)), uav_alt_, uav_heading_,
			stationary_uav_vel_, report, daa_output));
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(uav_lat_lon_(0), nan), uav_alt_, uav_heading_,
			stationary_uav_vel_, report, daa_output));

	// WHEN: The traffic position becomes non-finite.
	report.lat = nan;
	EXPECT_FALSE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, stationary_uav_vel_, report, daa_output));

	// WHEN: Either aircraft advertises a non-finite velocity.
	report = create_relative_report(valid_traffic);
	report.hor_velocity = inf;
	EXPECT_FALSE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, stationary_uav_vel_, report, daa_output));

	report = create_relative_report(valid_traffic);

	// THEN: The wrapper fails and never publishes conflict output.
	EXPECT_FALSE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, matrix::Vector3f(0.f, nan, 0.f), report, daa_output));
}

// WHY: Crosstrack mode depends on finite headings, and the wrapper must block invalid values before delegating.
// WHAT: Select crosstrack mode, inject NaN headings on both the traffic and ownship sides, and verify
// `handle_traffic()` fails.
TEST_F(AdsbConflictTest, CrosstrackRejectsNonFiniteHeadings)
{
	// GIVEN: Crosstrack mode with a valid approaching encounter.
	AdsbConflict adsb_conflict;
	const RelativeTrafficScenario approaching_traffic{200.f, 90.f, 0.f, 270.f, 30.f, 0.f};
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));

	detect_and_avoid_s daa_output{};
	transponder_report_s report = create_relative_report(approaching_traffic);
	const float nan = std::numeric_limits<float>::quiet_NaN();

	// WHEN: The ownship heading is non-finite.
	// THEN: Crosstrack processing rejects the encounter.
	EXPECT_FALSE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, nan, stationary_uav_vel_, report, daa_output));

	// WHEN: The traffic heading is non-finite.
	report.heading = nan;
	// THEN: Crosstrack processing rejects the encounter.
	EXPECT_FALSE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, stationary_uav_vel_, report, daa_output));
}

// WHY: `try_updating_params()` is the last line of defense against invalid runtime tuning.
// WHAT: Select each supported standard, validate a good parameter set, then
// break a required parameter and confirm the update is rejected.
TEST_F(AdsbConflictTest, UsesSelectedStandardForParamValidation)
{
	// GIVEN: A wrapper that can switch between F3442 and crosstrack validation rules.
	AdsbConflict adsb_conflict;
	constexpr float invalid_bound{-1.f};

	// WHEN: F3442 is selected with valid parameters, then a required bound is made invalid.
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	EXPECT_TRUE(adsb_conflict.try_updating_params());
	set_f3442_params(invalid_bound, 10.f, 100.f, 50.f, 30, 40);
	EXPECT_FALSE(adsb_conflict.try_updating_params());

	// WHEN: Crosstrack is selected with valid parameters, then a required bound is made invalid.
	set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	EXPECT_TRUE(adsb_conflict.try_updating_params());
	set_crosstrack_params(invalid_bound, 500.f, 60);

	// THEN: Each standard validates against its own parameter set.
	EXPECT_FALSE(adsb_conflict.try_updating_params());
}

// WHY: The F3442 path is expected to preserve measured geometry while returning
// the correct severity level.
// WHAT: Run a near-collision scenario through `handle_traffic()` with the
// F3442 standard and verify level, distance, and head-on encounter timing outputs.
TEST_F(AdsbConflictTest, F3442ConflictOutputMatchesExpectedStats)
{
	// GIVEN: F3442 mode with valid parameters and a near-collision encounter.
	AdsbConflict adsb_conflict;
	const RelativeTrafficScenario near_collision_traffic{19.f, 90.f, 9.f, uav_heading_, 5.f, 0.f};
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	detect_and_avoid_s daa_output{};
	const transponder_report_s report = create_relative_report(near_collision_traffic);
	const float expected_relative_speed = hypotf(near_collision_traffic.hor_speed_m_s, near_collision_traffic.ver_speed_m_s);
	const float expected_min_dist_time_s = near_collision_traffic.distance_m / expected_relative_speed;

	// WHEN: The wrapper evaluates the encounter.
	ASSERT_TRUE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, stationary_uav_vel_, report, daa_output));

	// THEN: It reports the expected severity, geometry, and head-on minimum-distance time.
	EXPECT_EQ(daa_output.conflict_level, detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL);
	EXPECT_NEAR(daa_output.aircraft_dist_hor, near_collision_traffic.distance_m, 0.1f);
	EXPECT_NEAR(daa_output.aircraft_dist_vert, near_collision_traffic.altitude_offset_m, 0.1f);
	EXPECT_NEAR(daa_output.expected_min_dist_time, expected_min_dist_time_s, 0.1f);
}

// WHY: The crosstrack path has different semantics than F3442.
// WHAT: Run a representative approaching conflict through crosstrack mode and
// verify the wrapper reports a high conflict with bounded cross-track, vertical, and timing outputs.
TEST_F(AdsbConflictTest, CrosstrackConflictOutputMatchesExpectedThresholds)
{
	// GIVEN: Crosstrack mode with valid parameters and an approaching traffic encounter.
	AdsbConflict adsb_conflict;
	const RelativeTrafficScenario approaching_traffic{200.f, 90.f, 0.f, 270.f, 30.f, 0.f};
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	detect_and_avoid_s daa_output{};
	const transponder_report_s report = create_relative_report(approaching_traffic);
	const float expected_min_dist_time_s = approaching_traffic.distance_m / approaching_traffic.hor_speed_m_s;

	// WHEN: The wrapper evaluates the encounter.
	ASSERT_TRUE(adsb_conflict.handle_traffic(uav_lat_lon_, uav_alt_, uav_heading_, stationary_uav_vel_, report, daa_output));

	// THEN: It exposes the expected high-severity crosstrack metrics.
	EXPECT_EQ(daa_output.conflict_level, detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH);
	EXPECT_LT(fabsf(daa_output.aircraft_dist_hor), 500.f);
	EXPECT_NEAR(daa_output.aircraft_dist_vert, approaching_traffic.altitude_offset_m, 0.1f);
	EXPECT_NEAR(daa_output.expected_min_dist_time, expected_min_dist_time_s, 0.1f);
}
