/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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
 * @file TEST_VTEOrientation.cpp
 * @brief Unit test VTEOrientation.cpp
 *
 * @author Jonas Perolini <jonspero@me.com>
 *
 */

#include <gtest/gtest.h>

#include <cmath>
#include <matrix/math.hpp>
#include <memory>

#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/fiducial_marker_yaw_report.h>
#include <uORB/topics/vision_target_est_orientation.h>
#include <uORB/topics/vte_aid_source1d.h>
#include <uORB/uORBManager.hpp>

#include "Orientation/VTEOrientation.h"
#include "VTETestHelper.hpp"

namespace vte = vision_target_estimator;

namespace
{
using namespace time_literals;

static constexpr float kTolerance = 1e-4f;
static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kTwoPi = 2.f * kPi;
static constexpr hrt_abstime kStepUs = 1_ms;
static constexpr float kDefaultEvYawNoise = 0.5f;
static constexpr float kDefaultEvYawVar = kDefaultEvYawNoise * kDefaultEvYawNoise;

class VTEOrientationTestable : public vte::VTEOrientation
{
public:
	void updateParamsPublic() { updateParams(); }
};

} // namespace

class VTEOrientationTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite() { uORB::Manager::initialize(); }

	void SetUp() override
	{
		param_control_autosave(false);
		vte_test::useFakeTime();

		setParamFloat("VTE_YAW_UNC_IN", 0.2f);
		setParamFloat("VTE_EVA_NOISE", kDefaultEvYawNoise);
		setParamFloat("VTE_YAW_NIS_THRE", 3.84f);

		_vte = std::make_unique<VTEOrientationTestable>();
		ASSERT_TRUE(_vte->init());
		_vte->updateParamsPublic();

		_vision_pub = std::make_unique<uORB::Publication<fiducial_marker_yaw_report_s>>(ORB_ID(fiducial_marker_yaw_report));
		_aid_sub = std::make_unique<uORB::SubscriptionData<vte_aid_source1d_s>>(ORB_ID(vte_aid_ev_yaw));
		_state_sub = std::make_unique<uORB::SubscriptionData<vision_target_est_orientation_s>>(ORB_ID(vision_target_est_orientation));

		vte_test::flushSubscription(_aid_sub);
		vte_test::flushSubscription(_state_sub);
	}

	void TearDown() override
	{
		_param_guard.restore();
		param_control_autosave(true);
		_state_sub.reset();
		_aid_sub.reset();
		_vision_pub.reset();

		_vte.reset();
		vte_test::useRealTime();
		// Keep the uORB manager alive; parameters retain uORB handles across tests.
	}

	void setParamFloat(const char *name, float value)
	{
		ASSERT_TRUE(_param_guard.setFloat(name, value));
	}

	void publishVisionYaw(float yaw, float yaw_var, hrt_abstime timestamp)
	{
		ASSERT_TRUE(vte_test::publishVisionYaw(*_vision_pub, yaw, yaw_var, timestamp));
	}

	void enableVisionFusion()
	{
		vte::SensorFusionMaskU mask{};
		mask.flags.use_vision_pos = 1;
		_vte->setVteAidMask(mask.value);
	}

	std::unique_ptr<VTEOrientationTestable> _vte;
	std::unique_ptr<uORB::Publication<fiducial_marker_yaw_report_s>> _vision_pub;
	std::unique_ptr<uORB::SubscriptionData<vte_aid_source1d_s>> _aid_sub;
	std::unique_ptr<uORB::SubscriptionData<vision_target_est_orientation_s>> _state_sub;

	vte_test::ParamGuard _param_guard{};
};

// WHY: The estimator must initialize from the first valid yaw measurement.
// WHAT: Publish a valid yaw and verify state and innovation messages.
TEST_F(VTEOrientationTest, InitFromVisionYawPublishesOrientation)
{
	// GIVEN: vision fusion is enabled and the first measurement has finite yaw and variance.
	enableVisionFusion();

	const float yaw_meas = 0.5f;
	publishVisionYaw(yaw_meas, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the estimator processes the first yaw observation.
	_vte->update();

	// THEN: the state initializes from that sample and publishes a fused innovation report.
	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	EXPECT_NEAR(state.yaw, yaw_meas, kTolerance);
	EXPECT_NEAR(state.yaw_rate, 0.f, kTolerance);
	const float meas_var = fmaxf(0.01f, kDefaultEvYawVar);
	const float expected_cov = (0.2f * meas_var) / (0.2f + meas_var);
	EXPECT_NEAR(state.cov_yaw, expected_cov, kTolerance);

	ASSERT_TRUE(_aid_sub->update());
	const auto aid = _aid_sub->get();
	EXPECT_NEAR(aid.observation_variance, kDefaultEvYawVar, kTolerance);
	EXPECT_EQ(aid.fusion_status, static_cast<uint8_t>(vte::FusionStatus::STATUS_FUSED_CURRENT));
}

// WHY: Fusion should be disabled when the aid mask is empty.
// WHAT: Publish a valid yaw without enabling vision fusion and expect no
// output.
TEST_F(VTEOrientationTest, DoesNotFuseWhenVisionDisabled)
{
	// GIVEN: a valid yaw report but no enabled aid source.
	publishVisionYaw(0.2f, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the estimator updates.
	_vte->update();

	// THEN: no state or innovation message is published.
	EXPECT_FALSE(_aid_sub->update());
	EXPECT_FALSE(_state_sub->update());
}

// WHY: Corrupt yaw measurements should not initialize or fuse.
// WHAT: Publish NaN yaw and ensure no outputs are produced.
TEST_F(VTEOrientationTest, RejectsInvalidYaw)
{
	// GIVEN: vision fusion is enabled but the yaw field is invalid.
	enableVisionFusion();

	publishVisionYaw(NAN, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the estimator processes the sample.
	_vte->update();

	// THEN: the sample is ignored.
	EXPECT_FALSE(_aid_sub->update());
	EXPECT_FALSE(_state_sub->update());
}

// WHY: Vision yaw variance must be finite for fusion.
// WHAT: Publish NaN variance and ensure no outputs are produced.
TEST_F(VTEOrientationTest, RejectsInvalidYawVariance)
{
	// GIVEN: vision fusion is enabled but the reported variance is invalid.
	enableVisionFusion();

	publishVisionYaw(0.1f, NAN, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the estimator processes the sample.
	_vte->update();

	// THEN: the sample is rejected before fusion.
	EXPECT_FALSE(_aid_sub->update());
	EXPECT_FALSE(_state_sub->update());
}

// WHY: Stale yaw data can destabilize the filter.
// WHAT: Set a tiny timeout and verify stale data is ignored.
TEST_F(VTEOrientationTest, RejectsStaleMeasurement)
{
	// GIVEN: vision fusion is enabled and the sample timestamp is already stale.
	enableVisionFusion();

	const hrt_abstime meas_timeout = 1_ms;
	_vte->setMeasRecentTimeout(meas_timeout);

	const hrt_abstime stale_time = vte_test::nowUs() - (meas_timeout + 1_ms);
	publishVisionYaw(0.1f, 0.01f, stale_time);

	// WHEN: the estimator updates.
	_vte->update();

	// THEN: nothing is fused or published.
	EXPECT_FALSE(_aid_sub->update());
	EXPECT_FALSE(_state_sub->update());
}

// WHY: Measurement variance must never drop below the configured floor.
// WHAT: Provide a tiny variance and verify the floor is applied.
TEST_F(VTEOrientationTest, YawNoiseFloor)
{
	// GIVEN: vision fusion is enabled and the configured floor is above the reported variance.
	enableVisionFusion();

	static constexpr float kEvNoise = 0.2f;
	setParamFloat("VTE_EVA_NOISE", kEvNoise);
	_vte->updateParamsPublic();

	publishVisionYaw(0.3f, 0.0f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the estimator fuses the sample.
	_vte->update();

	// THEN: the innovation log uses the configured floor instead of zero variance.
	ASSERT_TRUE(_aid_sub->update());
	const auto aid = _aid_sub->get();
	EXPECT_NEAR(aid.observation_variance, kEvNoise * kEvNoise, kTolerance);
}

// WHY: NIS gating protects against yaw outliers.
// WHAT: Initialize at yaw 0, then fuse a far measurement and expect
// rejection.
TEST_F(VTEOrientationTest, RejectsOutlierNis)
{
	// GIVEN: an initialized estimator with a very small NIS threshold.
	enableVisionFusion();
	setParamFloat("VTE_YAW_NIS_THRE", 0.2f);
	_vte->updateParamsPublic();

	publishVisionYaw(0.f, 0.01f, vte_test::advanceMicroseconds(kStepUs));
	_vte->update();

	ASSERT_TRUE(_state_sub->update());
	vte_test::flushSubscription(_aid_sub);

	publishVisionYaw(kPi, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: a far-away yaw sample is fused.
	_vte->update();

	// THEN: the innovation is rejected and the state stays near the initialized yaw.
	ASSERT_TRUE(_aid_sub->update());
	const auto aid = _aid_sub->get();
	EXPECT_EQ(aid.fusion_status,
		  static_cast<uint8_t>(vte::FusionStatus::STATUS_REJECT_NIS));

	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	EXPECT_NEAR(state.yaw, 0.f, 0.1f);
}

// WHY: Wrap handling should not average 0 and 2pi to pi.
// WHAT: Toggle measurements near 0 and 2pi and verify yaw stays near zero.
TEST_F(VTEOrientationTest, WrapsAcrossZeroAndTwoPi)
{
	// GIVEN: an initialized estimator with two measurements straddling the wrap boundary.
	enableVisionFusion();

	const float yaw_near_zero = 0.01f;
	const float yaw_near_two_pi = kTwoPi - 0.013f;

	publishVisionYaw(yaw_near_zero, 0.01f, vte_test::advanceMicroseconds(kStepUs));
	_vte->update();

	publishVisionYaw(yaw_near_two_pi, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: both measurements are fused in sequence.
	_vte->update();

	// THEN: the estimate stays close to zero instead of jumping toward pi.
	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	const float expected = matrix::wrap_pi(yaw_near_two_pi);

	EXPECT_NEAR(state.yaw, expected, 0.1f);
	EXPECT_LT(fabsf(state.yaw), 0.2f);
}

// WHY: Initial yaw uncertainty is only meant to seed a new estimator instance.
// WHAT: Change VTE_YAW_UNC_IN while the filter is running and verify the active estimator is not reset.
TEST_F(VTEOrientationTest, DoesNotResetOnYawUncChangeWhileRunning)
{
	// GIVEN: an already running estimator with a fused yaw state.
	enableVisionFusion();

	static constexpr float kEvNoise = 0.2f;
	static constexpr float kEvVar = kEvNoise * kEvNoise;
	setParamFloat("VTE_EVA_NOISE", kEvNoise);
	_vte->updateParamsPublic();

	publishVisionYaw(0.2f, kEvVar, vte_test::advanceMicroseconds(kStepUs));
	_vte->update();
	ASSERT_TRUE(_state_sub->update());
	const auto state_before = _state_sub->get();

	setParamFloat("VTE_YAW_UNC_IN", 2.0f);
	_vte->updateParamsPublic();

	publishVisionYaw(0.2f, kEvVar, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: the initial-uncertainty parameter changes while the estimator keeps running.
	_vte->update();

	// THEN: the live state keeps converging instead of being reinitialized.
	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	EXPECT_NEAR(state.yaw, 0.2f, 0.1f);
	EXPECT_LT(state.cov_yaw, state_before.cov_yaw);
}

// WHY: Delayed yaw measurements should follow the OOSM fusion path.
// WHAT: Populate history, then fuse a delayed measurement and expect FUSED_OOSM.
TEST_F(VTEOrientationTest, FusesOosmYawMeasurement)
{
	// GIVEN: an estimator with enough history for a delayed yaw sample.
	enableVisionFusion();
	setParamFloat("VTE_YAW_NIS_THRE", 100.f);
	_vte->updateParamsPublic();

	hrt_abstime first_predict_time = 0;

	for (int i = 0; i < 3; ++i) {
		const hrt_abstime sample_time = vte_test::advanceMicroseconds(kStepUs);

		publishVisionYaw(0.1f, 0.01f, sample_time);
		_vte->update();

		if (_aid_sub->update() && (first_predict_time == 0)) {
			first_predict_time = _aid_sub->get().time_last_predict;
		}

		(void)_state_sub->update();
	}

	ASSERT_GT(first_predict_time, 0u);

	vte_test::advanceMicroseconds(30_ms);
	const hrt_abstime oosm_time = first_predict_time;
	publishVisionYaw(0.12f, 0.01f, oosm_time);

	// WHEN: a measurement arrives delayed but still inside the OOSM window.
	_vte->update();

	// THEN: the OOSM path is taken and reports replayed history steps.
	ASSERT_TRUE(_aid_sub->update());
	const auto aid = _aid_sub->get();
	EXPECT_EQ(aid.fusion_status, static_cast<uint8_t>(vte::FusionStatus::STATUS_FUSED_OOSM));
	EXPECT_GT(aid.history_steps, 0u);
}

// WHY: A long scheduling gap should reset the filter instead of predicting across stale time.
// WHAT: Initialize once, wait past the allowed prediction gap, then verify a fresh measurement re-initializes cleanly.
TEST_F(VTEOrientationTest, ResetsFilterOnStalePredictionGap)
{
	// GIVEN: an initialized estimator that then experiences a gap longer than the allowed prediction horizon.
	enableVisionFusion();

	publishVisionYaw(0.1f, 0.01f, vte_test::advanceMicroseconds(kStepUs));
	_vte->update();

	ASSERT_TRUE(_state_sub->update());
	EXPECT_NEAR(_state_sub->get().yaw, 0.1f, kTolerance);

	vte_test::flushSubscription(_aid_sub);
	vte_test::flushSubscription(_state_sub);

	vte_test::advanceMicroseconds(120_ms);

	// WHEN: the estimator updates after the stale gap and then sees a fresh measurement.
	_vte->update();

	EXPECT_FALSE(_aid_sub->update());
	EXPECT_FALSE(_state_sub->update());

	publishVisionYaw(-0.25f, 0.01f, vte_test::advanceMicroseconds(kStepUs));
	_vte->update();

	// THEN: the stale state is dropped and the fresh sample initializes a new current fusion.
	ASSERT_TRUE(_aid_sub->update());
	EXPECT_EQ(_aid_sub->get().fusion_status,
		  static_cast<uint8_t>(vte::FusionStatus::STATUS_FUSED_CURRENT));

	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	EXPECT_NEAR(state.yaw, -0.25f, kTolerance);
	EXPECT_NEAR(state.yaw_rate, 0.f, kTolerance);
}

// WHY: Orientation validity must reflect the configured timeout.
// WHAT: Set timeout to zero and confirm orientation_valid is false.
TEST_F(VTEOrientationTest, TargetValidityTimeout)
{
	// GIVEN: an estimator with zero target-valid timeout.
	enableVisionFusion();
	_vte->setTargetValidTimeout(0);

	publishVisionYaw(0.1f, 0.01f, vte_test::advanceMicroseconds(kStepUs));

	// WHEN: a valid sample is fused.
	_vte->update();

	// THEN: the published state is immediately marked invalid.
	ASSERT_TRUE(_state_sub->update());
	const auto state = _state_sub->get();
	EXPECT_FALSE(state.orientation_valid);
}
