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
 * @file VTEOrientation.cpp
 * @brief Estimate the orientation of a target by processing and fusing sensor
 * data in a Kalman Filter.
 *
 * @author Jonas Perolini <jonspero@me.com>
 *
 */

#include <px4_platform_common/defines.h>

#include "VTEOrientation.h"


namespace vision_target_estimator
{

using namespace matrix;
using OrientationStateVec = KF_orientation::VectorState;

VTEOrientation::VTEOrientation() : ModuleParams(nullptr)
{
	_vte_aid_ev_yaw_pub.advertise();
	_target_orientation_pub.advertise();

	updateParams();
}

VTEOrientation::~VTEOrientation() = default;

bool VTEOrientation::init()
{
	_target_est_yaw.resetHistory();
	return true;
}

void VTEOrientation::resetFilter()
{
	_estimator_initialized = false;
	_target_est_yaw.resetHistory();
}

void VTEOrientation::update()
{
	if (_parameter_update_sub.updated()) {
		updateParams();
	}

	checkMeasurementInputs();

	// Predict the target yaw state using the configured kinematic model.
	if (_estimator_initialized) {
		const hrt_abstime now_us = hrt_absolute_time();

		if (now_us < _last_predict) {
			resetFilter();
			PX4_WARN("VTE orientation invalid _last_predict time");
			return;
		}

		const uint64_t dt_us = now_us - _last_predict;

		// Guard against long gaps; this estimator is expected to run near 50 Hz.
		static constexpr uint64_t kMaxValidDeltaTimeUs = 100_ms;

		if (dt_us > kMaxValidDeltaTimeUs) {
			resetFilter();
			PX4_WARN("VTE orientation stale, resetting filter");
			return;
		}

		predictionStep(dt_us * kMicrosecondsToSeconds);
		_last_predict = now_us;
	}

	// Update with the latest observations and publish any resulting innovations.
	if (performUpdateStep()) {
		_last_update = _last_predict;
	}

	if (_estimator_initialized) {
		// Store the post-fusion posterior snapshot at the current timestamp for OOSM fusion.
		_target_est_yaw.pushHistory(_last_predict);
		publishTarget();
	}
}

bool VTEOrientation::initEstimator(const VisionObs &vision_obs)
{
	// Until a sensor measures the yaw rate, the estimator starts with zero yaw-rate.
	OrientationStateVec state_init{};

	state_init(KF_orientation::kYaw) = vision_obs.yaw;

	OrientationStateVec state_var_init;
	state_var_init.setAll(fmaxf(_param_vte_yaw_unc_in.get(), kMinVariance));

	_target_est_yaw.setState(state_init);
	_target_est_yaw.setStateCovarianceDiag(state_var_init);
	_target_est_yaw.resetHistory();

	PX4_DEBUG("Orientation filter init yaw: %.2f [rad] yaw_rate: %.2f [rad/s]",
		  (double)state_init(KF_orientation::kYaw),
		  (double)state_init(KF_orientation::kYawRate));

	PX4_DEBUG("VTE Orientation Estimator properly initialized.");
	_estimator_initialized = true;
	_last_update = hrt_absolute_time();
	_last_predict = _last_update;

	return true;
}

void VTEOrientation::predictionStep(float dt)
{
	_target_est_yaw.setYawAccVar(fmaxf(_param_vte_yaw_acc_unc.get(), kMinVariance));
	_target_est_yaw.predict(dt);
}

bool VTEOrientation::performUpdateStep()
{
	VisionObs vision_obs{};

	if (!_vte_aid_mask.flags.use_vision_pos || !processObsVision(vision_obs)) {
		return false;
	}

	if (!_estimator_initialized && !initEstimator(vision_obs)) {
		return false;
	}

	return fuseMeas(vision_obs);
}

bool VTEOrientation::isVisionDataValid(const fiducial_marker_yaw_report_s &fiducial_marker_yaw) const
{
	if (!isMeasRecent(fiducial_marker_yaw.timestamp_sample)) {
		PX4_DEBUG("Vision yaw is outdated!"); // TODO: throttle, similar to _vision_pos_warn_last
		return false;
	}

	if (!PX4_ISFINITE(fiducial_marker_yaw.yaw_ned)) {
		PX4_DEBUG("Vision yaw is corrupt!"); // TODO: throttle, similar to _vision_pos_warn_last
		return false;
	}

	if (!PX4_ISFINITE(fiducial_marker_yaw.yaw_var_ned)) {
		PX4_DEBUG("Vision yaw var is corrupt!"); // TODO: throttle, similar to _vision_pos_warn_last
		return false;
	}

	return true;
}

bool VTEOrientation::processObsVision(VisionObs &vision_obs)
{
	fiducial_marker_yaw_report_s fiducial_marker_yaw;

	if (!_fiducial_marker_yaw_report_sub.update(&fiducial_marker_yaw) ||
	    !isVisionDataValid(fiducial_marker_yaw)) {
		return false;
	}

	const float min_ev_angle_var = sq(fmaxf(_param_vte_ev_angle_noise.get(), kMinObservationNoise));
	const float yaw_unc = fmaxf(fiducial_marker_yaw.yaw_var_ned, min_ev_angle_var);

	vision_obs.timestamp = fiducial_marker_yaw.timestamp_sample;
	vision_obs.yaw = wrap_pi(fiducial_marker_yaw.yaw_ned);
	vision_obs.yaw_var = yaw_unc;

	return true;
}

bool VTEOrientation::fuseMeas(const VisionObs &vision_obs)
{
	vte_aid_source1d_s target_innov = {};
	const float nis_threshold = fmaxf(_param_vte_yaw_nis_thre.get(), kMinNisThreshold);

	target_innov.timestamp_sample = vision_obs.timestamp;
	target_innov.timestamp = hrt_absolute_time();
	target_innov.time_last_predict = _last_predict;
	target_innov.time_since_meas_ms = static_cast<float>(signedTimeDiffUs(
			_last_predict, vision_obs.timestamp)) * kMicrosecondsToMilliseconds;

	OrientationStateVec meas_h_theta{};
	meas_h_theta(KF_orientation::kYaw) = 1.f;

	const KF_orientation::ScalarMeas meas_input{
		vision_obs.timestamp, vision_obs.yaw, vision_obs.yaw_var, meas_h_theta};

	target_innov.observation = meas_input.val;
	target_innov.observation_variance = meas_input.unc;

	const FusionResult result = _target_est_yaw.fuseScalarAtTime(meas_input, _last_predict, nis_threshold);

	target_innov.innovation          = result.innov;
	target_innov.innovation_variance = result.innov_var;
	target_innov.test_ratio          = result.test_ratio;
	target_innov.fusion_status       = static_cast<uint8_t>(result.status);
	target_innov.history_steps       = result.history_steps;

	_vte_aid_ev_yaw_pub.publish(target_innov);

	return (result.status == FusionStatus::STATUS_FUSED_CURRENT || result.status == FusionStatus::STATUS_FUSED_OOSM);
}

void VTEOrientation::publishTarget()
{
	vision_target_est_orientation_s &vision_target_orientation = _orientation_msg;
	vision_target_orientation = {};

	const OrientationStateVec &state = _target_est_yaw.getState();
	const OrientationStateVec state_var = _target_est_yaw.getStateCovarianceDiag();

	vision_target_orientation.timestamp = _last_predict;
	vision_target_orientation.orientation_valid = !hasTimedOut(_last_update, _target_valid_timeout_us);

	vision_target_orientation.yaw = state(KF_orientation::kYaw);
	vision_target_orientation.cov_yaw = state_var(KF_orientation::kYaw);

	vision_target_orientation.yaw_rate = state(KF_orientation::kYawRate);
	vision_target_orientation.cov_yaw_rate = state_var(KF_orientation::kYawRate);

	_target_orientation_pub.publish(vision_target_orientation);
}

void VTEOrientation::checkMeasurementInputs()
{
}

void VTEOrientation::updateParams()
{
	parameter_update_s pupdate;
	_parameter_update_sub.copy(&pupdate);

	ModuleParams::updateParams();
}

} // namespace vision_target_estimator
