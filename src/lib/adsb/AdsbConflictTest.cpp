#include <gtest/gtest.h>

#include "AdsbConflict.h"

#include <parameters/param.h>

#include <cmath>
#include <limits>

namespace
{
const matrix::Vector2d kUavLatLon{32.617013, -96.490564};
constexpr float kUavAlt{1000.f};
constexpr float kUavHeading{0.f};
const matrix::Vector3f kStationaryUavVel{0.f, 0.f, 0.f};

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

void set_crosstrack_params(float horizontal_separation_m, float vertical_separation_m, int collision_time_s)
{
	param_set(param_handle(px4::params::NAV_TRAFF_A_HOR), &horizontal_separation_m);
	param_set(param_handle(px4::params::NAV_TRAFF_A_VER), &vertical_separation_m);
	param_set(param_handle(px4::params::NAV_TRAFF_COLL_T), &collision_time_s);
}

transponder_report_s create_relative_report(float distance_m, float bearing_deg, float altitude_offset_m,
		float heading_deg, float hor_speed_m_s, float ver_speed_m_s)
{
	transponder_report_s report{};
	report.timestamp = hrt_absolute_time();
	waypoint_from_heading_and_distance(kUavLatLon(0), kUavLatLon(1), bearing_deg, distance_m, &report.lat, &report.lon);
	report.altitude = kUavAlt + altitude_offset_m;
	report.heading = heading_deg;
	report.hor_velocity = hor_speed_m_s;
	report.ver_velocity = ver_speed_m_s;
	return report;
}
} // namespace

class AdsbConflictTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
		set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
		set_crosstrack_params(500.f, 500.f, 60);
	}
};

// WHY: Standard selection is the top-level safety switch for the ADS-B conflict library.
// WHAT: Accept the supported standards and reject an unknown value before any conflict calculations run.
TEST_F(AdsbConflictTest, RejectsUnknownDaaStandard)
{
	// GIVEN: A fresh ADS-B conflict wrapper before any standard is selected.
	AdsbConflict adsb_conflict;

	// WHEN: The caller selects each supported standard and then an unknown one.
	EXPECT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	EXPECT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));

	// THEN: Only the supported standards are accepted.
	EXPECT_FALSE(adsb_conflict.try_setting_DAA_standard(99));
}

// WHY: The library normalizes raw transponder and ownship data before delegating to a DAA standard.
// WHAT: Convert representative traffic and ownship inputs and verify the packed aircraft state matches the expected geometry and speed conventions.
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
	aircraft_state_s uav_state{};
	adsb_conflict.uav_state_to_aircraft_state(matrix::Vector2d(46.6, 6.6), 500.f, 135.f,
			matrix::Vector3f(3.f, 4.f, -2.f), uav_state);

	// THEN: Horizontal speed is packed as magnitude and vertical speed follows DAA sign conventions.
	EXPECT_DOUBLE_EQ(uav_state.lat_lon(0), 46.6);
	EXPECT_DOUBLE_EQ(uav_state.lat_lon(1), 6.6);
	EXPECT_FLOAT_EQ(uav_state.altitude, 500.f);
	EXPECT_FLOAT_EQ(uav_state.heading, 135.f);
	EXPECT_FLOAT_EQ(uav_state.hor_vert_velocity(0), 5.f);
	EXPECT_FLOAT_EQ(uav_state.hor_vert_velocity(1), 2.f);
}

// WHY: Input validation must fail closed so NaNs and infinities never reach the conflict algorithms.
// WHAT: Feed non-finite coordinates and velocities into `handle_traffic()` and verify the library rejects them.
TEST_F(AdsbConflictTest, RejectsNonFiniteCoordinatesAndVelocities)
{
	// GIVEN: F3442 mode with an otherwise valid traffic encounter.
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));

	detect_and_avoid_s daa_output{};
	transponder_report_s report = create_relative_report(200.f, 90.f, 0.f, 0.f, 30.f, 0.f);
	const float nan = std::numeric_limits<float>::quiet_NaN();

	// WHEN: Any ownship coordinate becomes non-finite.
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(nan, kUavLatLon(1)), kUavAlt, kUavHeading,
			kStationaryUavVel, report, daa_output));
	EXPECT_FALSE(adsb_conflict.handle_traffic(matrix::Vector2d(kUavLatLon(0), nan), kUavAlt, kUavHeading,
			kStationaryUavVel, report, daa_output));

	// WHEN: The traffic position becomes non-finite.
	report.lat = nan;
	EXPECT_FALSE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading, kStationaryUavVel, report, daa_output));

	// WHEN: Either aircraft advertises a non-finite velocity.
	report = create_relative_report(200.f, 90.f, 0.f, 0.f, 30.f, 0.f);
	report.hor_velocity = std::numeric_limits<float>::infinity();
	EXPECT_FALSE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading, kStationaryUavVel, report, daa_output));

	report = create_relative_report(200.f, 90.f, 0.f, 0.f, 30.f, 0.f);

	// THEN: The wrapper fails closed and never publishes conflict output.
	EXPECT_FALSE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading,
			matrix::Vector3f(0.f, nan, 0.f), report, daa_output));
}

// WHY: Crosstrack mode depends on finite headings, and the wrapper must block invalid values before delegating.
// WHAT: Select crosstrack mode, inject NaN headings on both the traffic and ownship sides, and verify `handle_traffic()` fails closed.
TEST_F(AdsbConflictTest, CrosstrackRejectsNonFiniteHeadings)
{
	// GIVEN: Crosstrack mode with a valid approaching encounter.
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));

	detect_and_avoid_s daa_output{};
	transponder_report_s report = create_relative_report(200.f, 90.f, 0.f, 270.f, 30.f, 0.f);
	const float nan = std::numeric_limits<float>::quiet_NaN();

	// WHEN: The traffic heading is non-finite.
	report.heading = nan;
	EXPECT_FALSE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading, kStationaryUavVel, report, daa_output));

	// WHEN: The ownship heading is non-finite.
	report.heading = 270.f;

	// THEN: Crosstrack processing rejects the encounter.
	EXPECT_FALSE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, nan, kStationaryUavVel, report, daa_output));
}

// WHY: `try_updating_params()` is the last line of defense against invalid runtime tuning.
// WHAT: Select each supported standard, validate a good parameter set, then break a required parameter and confirm the update is rejected.
TEST_F(AdsbConflictTest, UsesSelectedStandardForParamValidation)
{
	// GIVEN: A wrapper that can switch between F3442 and crosstrack validation rules.
	AdsbConflict adsb_conflict;

	// WHEN: F3442 is selected with valid parameters, then a required bound is made invalid.
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	EXPECT_TRUE(adsb_conflict.try_updating_params());
	set_f3442_params(-1.f, 10.f, 100.f, 50.f, 30, 40);
	EXPECT_FALSE(adsb_conflict.try_updating_params());

	// WHEN: Crosstrack is selected with valid parameters, then a required bound is made invalid.
	set_f3442_params(20.f, 10.f, 100.f, 50.f, 30, 40);
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	EXPECT_TRUE(adsb_conflict.try_updating_params());
	set_crosstrack_params(-1.f, 500.f, 60);

	// THEN: Each standard validates against its own parameter set.
	EXPECT_FALSE(adsb_conflict.try_updating_params());
}

// WHY: The F3442 path is expected to preserve measured geometry while returning the correct severity level.
// WHAT: Run a near-collision scenario through `handle_traffic()` with the F3442 standard and verify level, distance, and prediction outputs.
TEST_F(AdsbConflictTest, F3442ConflictOutputMatchesExpectedStats)
{
	// GIVEN: F3442 mode with valid parameters and a near-collision encounter.
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_F3442));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	detect_and_avoid_s daa_output{};
	const transponder_report_s report = create_relative_report(19.f, 90.f, 9.f, 0.f, 5.f, 0.f);

	// WHEN: The wrapper evaluates the encounter.
	ASSERT_TRUE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading, kStationaryUavVel, report, daa_output));

	// THEN: It reports the expected severity, geometry, and zero-time minimum distance.
	EXPECT_EQ(daa_output.conflict_level, detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL);
	EXPECT_NEAR(daa_output.aircraft_dist_hor, 19.f, 0.5f);
	EXPECT_NEAR(daa_output.aircraft_dist_vert, 9.f, 0.1f);
	EXPECT_FLOAT_EQ(daa_output.expected_min_dist_time, 0.f);
}

// WHY: The crosstrack path has different semantics than F3442 and must still expose the threshold data that justifies a conflict decision.
// WHAT: Run a representative approaching conflict through crosstrack mode and verify the wrapper reports a high conflict with bounded cross-track, vertical, and timing outputs.
TEST_F(AdsbConflictTest, CrosstrackConflictOutputMatchesExpectedThresholds)
{
	// GIVEN: Crosstrack mode with valid parameters and an approaching traffic encounter.
	AdsbConflict adsb_conflict;
	ASSERT_TRUE(adsb_conflict.try_setting_DAA_standard(detect_and_avoid_s::DAA_STANDARD_CROSSTRACK));
	ASSERT_TRUE(adsb_conflict.try_updating_params());

	detect_and_avoid_s daa_output{};
	const transponder_report_s report = create_relative_report(200.f, 90.f, 0.f, 270.f, 30.f, 0.f);

	// WHEN: The wrapper evaluates the encounter.
	ASSERT_TRUE(adsb_conflict.handle_traffic(kUavLatLon, kUavAlt, kUavHeading, kStationaryUavVel, report, daa_output));

	// THEN: It exposes the expected high-severity crosstrack metrics.
	EXPECT_EQ(daa_output.conflict_level, detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH);
	EXPECT_LT(fabsf(daa_output.aircraft_dist_hor), 500.f);
	EXPECT_NEAR(daa_output.aircraft_dist_vert, 0.f, 0.1f);
	EXPECT_NEAR(daa_output.expected_min_dist_time, 200.f / 30.f, 0.1f);
}
