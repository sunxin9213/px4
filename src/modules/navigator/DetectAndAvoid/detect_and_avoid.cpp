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
/**
 * @file detect_and_avoid.cpp
 *
 * Helper class to do detect and avoid traffic
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "../navigator.h"

#include <cinttypes>
#include <lib/mathlib/mathlib.h>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>

#include <parameters/param.h>
#include <systemlib/err.h>
#include <systemlib/mavlink_log.h>

#include <uORB/uORB.h>
#include <uORB/topics/vehicle_command.h>

using namespace time_literals;

DetectAndAvoid::DetectAndAvoid(Navigator *navigator) :
	MissionBlock(navigator, 0),
	ModuleParams(navigator)
{
	_detect_and_avoid_pub.advertise();
	_detect_and_avoid_most_urgent_pub.advertise();
	updateParams();
}

void DetectAndAvoid::reset()
{
	_is_activated = false;
	stop_fake_traffic();
	clear_conflicts();
}

void DetectAndAvoid::clear_conflicts()
{
	_traffic_buffer.clear();
	reset_most_urgent_conflict();
	_previous_action = DAA_ACTION::DISABLED;
	_prev_most_urgent_conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
	_time_last_buffer_clean = 0;
	_time_last_status_notif = 0;
	_time_last_traffic_ignored = 0;
	_time_last_landed_warning = 0;
}

void DetectAndAvoid::check_param_change()
{
	if (!_parameter_update_sub.updated()) {
		return;
	}

	PX4_DEBUG("DAA: Param update.");
	parameter_update_s pupdate;
	_parameter_update_sub.copy(&pupdate);
	update_runtime_control_params();

	if (!_daa_enabled) {
		PX4_INFO("DAA: module disabled");
		reset();
		publish_most_urgent_conflict();
		return;
	}

	if (!_is_activated) {
		on_activation();
		return;
	}
}

void DetectAndAvoid::updateParams()
{
	ModuleParams::updateParams();
	_daa_enabled = _param_daa_en.get();
	_daa_notif_state_s = math::max<int32_t>(0, _param_daa_notif_state.get());
	_daa_lvl_low_action_param = _param_daa_lvl_low_act.get();
	_daa_lvl_med_action_param = _param_daa_lvl_med_act.get();
	_daa_lvl_high_action_param = _param_daa_lvl_high_act.get();
	_daa_lvl_crit_action_param = _param_daa_lvl_crit_act.get();
	_nav_traff_avoid_mode = _param_nav_traff_avoid.get();
}

void DetectAndAvoid::update_runtime_control_params()
{
	int32_t daa_en = _daa_enabled ? 1 : 0;
	param_get(param_handle(px4::params::DAA_EN), &daa_en);
	_daa_enabled = daa_en > 0;

	int32_t daa_notif_state = _daa_notif_state_s;
	param_get(param_handle(px4::params::DAA_NOTIF_STATE), &daa_notif_state);
	_daa_notif_state_s = math::max<int32_t>(0, daa_notif_state);

	int32_t daa_lvl_low_action = _daa_lvl_low_action_param;
	param_get(param_handle(px4::params::DAA_LVL_LOW_ACT), &daa_lvl_low_action);
	_daa_lvl_low_action_param = daa_lvl_low_action;

	int32_t daa_lvl_med_action = _daa_lvl_med_action_param;
	param_get(param_handle(px4::params::DAA_LVL_MED_ACT), &daa_lvl_med_action);
	_daa_lvl_med_action_param = daa_lvl_med_action;

	int32_t daa_lvl_high_action = _daa_lvl_high_action_param;
	param_get(param_handle(px4::params::DAA_LVL_HIGH_ACT), &daa_lvl_high_action);
	_daa_lvl_high_action_param = daa_lvl_high_action;

	int32_t daa_lvl_crit_action = _daa_lvl_crit_action_param;
	param_get(param_handle(px4::params::DAA_LVL_CRIT_ACT), &daa_lvl_crit_action);
	_daa_lvl_crit_action_param = daa_lvl_crit_action;

	int32_t nav_traff_avoid_mode = _nav_traff_avoid_mode;
	param_get(param_handle(px4::params::NAV_TRAFF_AVOID), &nav_traff_avoid_mode);
	_nav_traff_avoid_mode = nav_traff_avoid_mode;
}

void DetectAndAvoid::on_inactivation()
{
	PX4_INFO(" DAA on inactivation");
	reset();
	publish_most_urgent_conflict();
}

void DetectAndAvoid::failed_activation()
{
	_is_activated = false;
	publish_most_urgent_conflict();

	PX4_ERR("DAA: No traffic check. Failed activation");

	mavlink_log_critical(&_mavlink_log_pub, "DAA fail. No traffic info.\t");
	events::send(events::ID("navigator_traffic_init_failed"), events::Log::Critical,
		     "DAA Failed activation, no traffic check");
}

void DetectAndAvoid::on_activation()
{
	updateParams();
	reset();

	if (!_daa_enabled) {
		PX4_WARN("DAA: module not enabled");
		return;
	}

	_active_daa_standard = _param_daa_standard.get();
	uint8_t daa_standard = _active_daa_standard;

	switch (daa_standard) {
	case detect_and_avoid_s::DAA_STANDARD_CROSSTRACK: {
			PX4_INFO("DAA: init using CROSSTRACK standard");
			break;
		}

	case detect_and_avoid_s::DAA_STANDARD_F3442: {
			PX4_INFO("DAA: init using F3442 standard");
			break;
		}

	default: {
			PX4_ERR("DAA: Failed activation, invalid DAA standard.");
			failed_activation();
			return;
		}
	}

	if (!_adsb_traffic.try_setting_DAA_standard(daa_standard)) {
		PX4_ERR("DAA: Failed activation, lib did not recognize DAA standard");
		failed_activation();
		return;
	}

	if (!try_setting_lib_params()) {
		PX4_ERR("DAA: Failed activation, invalid lib params");
		failed_activation();
		return;
	}

	PX4_INFO("DAA: Actions lvl: low: %d, med: %d, high: %d, crit: %d ", (int)_param_daa_lvl_low_act.get(),
		 (int)_param_daa_lvl_med_act.get(), (int)_param_daa_lvl_high_act.get(), (int)_param_daa_lvl_crit_act.get());

	PX4_INFO("DAA: init successful");
	_is_activated = true;
}

bool DetectAndAvoid::has_elapsed(hrt_abstime &last_time, const hrt_abstime interval)
{
	if ((last_time == 0) || (hrt_elapsed_time(&last_time) > interval)) {
		last_time = hrt_absolute_time();
		return true;
	}

	return false;
}

void DetectAndAvoid::on_active()
{
	bool most_urgent_conflict_updated = false;

	check_param_change();

	if (!_is_activated) {
		return;
	}

	if (!uav_pose_valid_and_updated()) {
		if (!_traffic_buffer.empty() || _most_urgent_conflict.conflict_level != detect_and_avoid_s::DAA_CONFLICT_LVL_NONE) {
			PX4_WARN("DAA: uav pose stale, clearing conflicts");
			clear_conflicts();
			publish_most_urgent_conflict();
		}

		return;
	}

	process_fake_traffic();

	if (try_removing_stale_conflicts()) {
		update_most_urgent_conflict();
		most_urgent_conflict_updated = true;
	}

	new_conflicts_pending_notif_s new_conflicts_pending_notif{};

	if (update_conflict_buffer(new_conflicts_pending_notif)) {
		update_most_urgent_conflict();
		most_urgent_conflict_updated = true;
	}

	notify_if_needed(new_conflicts_pending_notif);

	if (most_urgent_conflict_updated) {
		publish_most_urgent_conflict();
		evaluate_and_publish_action();

		// Update previous conflict level
		_prev_most_urgent_conflict_level = _most_urgent_conflict.conflict_level;
	}
}

void DetectAndAvoid::publish_most_urgent_conflict()
{
	detect_and_avoid_most_urgent_s daa_status;

	daa_status.timestamp = hrt_absolute_time();
	daa_status.unique_id = _most_urgent_conflict.unique_id.id;
	daa_status.unique_id_encoding = _most_urgent_conflict.unique_id.encoding;

	daa_status.has_action = conflict_lvl_requires_action(_most_urgent_conflict.conflict_level);
	daa_status.conflict_level = _most_urgent_conflict.conflict_level;
	daa_status.aircraft_dist = _most_urgent_conflict.aircraft_dist;

	_detect_and_avoid_most_urgent_pub.publish(daa_status);
}

bool DetectAndAvoid::try_removing_stale_conflicts()
{
	if (!has_elapsed(_time_last_buffer_clean, REMOVE_STALE_CONFLICTS_TIME)) {
		return false;
	}

	return stale_conflicts_removed();
}

void DetectAndAvoid::reset_most_urgent_conflict()
{
	PX4_DEBUG("DAA: reset most urgent buffer to null.");
	_most_urgent_conflict.unique_id.encoding = detect_and_avoid_s::UNIQUE_ID_ENCODING_ICAO;
	_most_urgent_conflict.unique_id.id = 0;
	_most_urgent_conflict.latest_update_timestamp = 0;
	_most_urgent_conflict.conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;
	_most_urgent_conflict.aircraft_dist = 9999;
}

void DetectAndAvoid::update_most_urgent_conflict()
{
	if (is_buffer_empty()) {
		PX4_DEBUG("DAA: update_most_urgent_conflict empty buffer.");
		reset_most_urgent_conflict();
		return;
	}

#if defined(DEBUG_BUILD)
	debug_print_buffer_status();
#endif

	conflict_info_s most_urgent_conflict;

	if (find_most_urgent_conflict(most_urgent_conflict)) {
		PX4_DEBUG("DAA: update_most_urgent_conflict success.");
		_most_urgent_conflict = most_urgent_conflict;
	}
}

bool DetectAndAvoid::eval_conflict_escalation_action(const DAA_ACTION requested_action) const
{
	if (requested_action <= DAA_ACTION::WARN_ONLY) {
		PX4_DEBUG("DAA: Escalation to Warn, no action published");
		return false;
	}

	DAA_ACTION current_nav_state = nav_state_to_equivalent_daa_action(_navigator->get_vstatus()->nav_state);

	// Only publish command if requested command is more critical than current navigator state.
	if (requested_action <= current_nav_state) {
		PX4_DEBUG("DAA: Requested action: %d less critical than current nav state: %d, no action published",
			  (int)requested_action,
			  (int)_navigator->get_vstatus()->nav_state);
		return false;
	}

	return true;
}

void DetectAndAvoid::publish_and_notify_action(const DAA_ACTION requested_action)
{
	// Publish action even if _previous_action == requested_action because _previous_action does not necessarily match the vehicle_status
	PX4_DEBUG("DAA: publish action %d", (int)requested_action);
	publish_action_command(requested_action);

	// Avoid spamming if the vehicle command does not go through
	if (_previous_action != requested_action) {
		notify_new_action(_most_urgent_conflict, requested_action);
	}
}

void DetectAndAvoid::evaluate_and_publish_action()
{
	if (_most_urgent_conflict.conflict_level == _prev_most_urgent_conflict_level) {
		return; // No change in conflict level, early return
	}

	const bool conflict_escalated = _most_urgent_conflict.conflict_level > _prev_most_urgent_conflict_level;

	DAA_ACTION requested_action = get_action_from_conflict_level(_most_urgent_conflict.conflict_level);
	PX4_DEBUG("DAA: Conflict %s,attempt to publish action %d",  conflict_escalated ? "escalation" : "reduction",
		  (int)requested_action);

	if (_navigator->get_land_detected()->landed) {

		if (!conflict_lvl_requires_action(_most_urgent_conflict.conflict_level)) {
			PX4_DEBUG("DAA: drone landed and no action required. No action sent");
			return;
		}

		NOTIFY_LANDED_ACT_CAUSE cause;

		if (_navigator->get_vstatus()->arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
			cause = NOTIFY_LANDED_ACT_CAUSE::CONFLICT_AND_ARMED;

		} else {
			cause = NOTIFY_LANDED_ACT_CAUSE::CONFLICT_AND_DISARMED;
		}

		if (has_elapsed(_time_last_landed_warning, static_cast<hrt_abstime>(_daa_notif_state_s) * 1_s)) {
			notify_action_on_ground(cause);
		}

		return;
	}

	if (conflict_escalated && eval_conflict_escalation_action(requested_action)) {
		publish_and_notify_action(requested_action);
		_previous_action = requested_action;
		return;
	}

	if (!conflict_escalated) {

		PX4_DEBUG("DAA: De-escalation, prev act %d, nav state %d, ", static_cast<int>(_previous_action),
			  _navigator->get_vstatus()->nav_state);
	}
}

void DetectAndAvoid::notify_if_needed(const new_conflicts_pending_notif_s &new_conflicts_pending_notif)
{
	bool main_conflict_pending_notif = false;

	for (const unique_id_s &new_conflict_id : new_conflicts_pending_notif) {
		if (same_unique_id(new_conflict_id, _most_urgent_conflict.unique_id)) {
			main_conflict_pending_notif = true;
			break;
		}
	}

	// Necessary to avoid a double notification when a new conflict is also the main conflict
	if (main_conflict_pending_notif) {
		notify_daa_status(_most_urgent_conflict, _prev_most_urgent_conflict_level, true);
		_time_last_status_notif = hrt_absolute_time();
	}

	for (const unique_id_s &new_conflict_id : new_conflicts_pending_notif) {
		if (main_conflict_pending_notif && same_unique_id(new_conflict_id, _most_urgent_conflict.unique_id)) {
			continue;
		}

		const int conflict_idx = find_unique_id_in_buffer(new_conflict_id);

		// No need to notify new conflicts that are not in the buffer anymore
		if (!is_valid_buffer_idx(conflict_idx)) {
			continue;
		}

		notify_new_conflict(_traffic_buffer[conflict_idx]);
	}

	if (main_conflict_pending_notif) {
		return;
	}

	// Always notify if the most urgent conflict level has changed.
	// Note that the conflict level can de-escalate but the action will not change.
	if (must_notify(_most_urgent_conflict.conflict_level, _time_last_status_notif,
			static_cast<hrt_abstime>(_daa_notif_state_s) * 1_s,
			_prev_most_urgent_conflict_level)) {
		notify_daa_status(_most_urgent_conflict, _prev_most_urgent_conflict_level);

		_time_last_status_notif = hrt_absolute_time();
	}
}

bool DetectAndAvoid::update_conflict_buffer(new_conflicts_pending_notif_s &new_conflicts_pending_notif)
{
	bool buffer_updated = false;
	transponder_report_s transponder_report{};

	for (uint8_t processed_reports = 0;
	     processed_reports < transponder_report_s::ORB_QUEUE_LENGTH && _traffic_sub.update(&transponder_report);
	     ++processed_reports) {

#if defined(DEBUG_BUILD)
		debug_print_transponder_report(transponder_report);
#endif

		if (!transponder_data_valid(transponder_report)) {
			PX4_DEBUG("DAA: transponder data not valid.");
			continue;
		}

		// Get unique ID, priority: ICAO > Callsign > UAS_ID
		unique_id_s unique_id;

		if (!get_unique_id(transponder_report, unique_id)) {
			PX4_DEBUG("DAA: No valid unique ID, early return");
			continue;
		}

		if (is_self_detection(unique_id)) {
			PX4_DEBUG("DAA: Self detection, early return.");
			continue;
		}

#if defined(DEBUG_BUILD)
		char unique_id_str[UTM_GUID_MSG_LENGTH];
		convert_unique_id_to_string(unique_id, unique_id_str, sizeof(unique_id_str));
		PX4_DEBUG("DAA: unique ID: %s (int:%lu)", unique_id_str, unique_id.id);
#endif

		// Compute DAA output (conflict level, distance to aircraft, ...) using the ADSB library
		detect_and_avoid_s daa_output;

		if (!analyse_transponder_report(transponder_report, daa_output)) {
			PX4_DEBUG("DAA: Failed to analyse transponder data, early return.");
			continue;
		}

		// Check if current icao exists in the buffer
		const int current_conflict_idx = find_unique_id_in_buffer(unique_id);
		const bool new_conflict = (current_conflict_idx == -1);

		if (daa_output.conflict_level == detect_and_avoid_s::DAA_CONFLICT_LVL_NONE && new_conflict) {
			continue;
		}

		// Calculate conflict info e.g. transform horizontal and vertical dist to overall distance to minimize the buffer size.
		conflict_info_s current_conflict {};
		process_daa_output(daa_output, unique_id, transponder_report.timestamp, current_conflict);

		// Publish DAA data for logging and preflight checks
		daa_output.unique_id = unique_id.id;
		daa_output.unique_id_encoding = unique_id.encoding;
		daa_output.timestamp = transponder_report.timestamp;

		_detect_and_avoid_pub.publish(daa_output);

#if defined(DEBUG_BUILD)
		PX4_DEBUG("DAA: transponder data processed, conflict detected.");
		debug_print_conflict_info(current_conflict);
#endif

		// Update buffer with current conflict and notify if necessary
		if (new_conflict) {

			if (!handle_new_conflict(current_conflict, new_conflicts_pending_notif)) {
				continue; // Buffer not updated
			}

			if (conflict_lvl_requires_warning(current_conflict.conflict_level)) {
				// Defer warning logs until the full ORB queue has been drained and
				// the final per-cycle priority order is known.
				new_conflicts_pending_notif.push_back(current_conflict.unique_id);
			}

		} else {

			if (!is_valid_buffer_idx(current_conflict_idx)) {
				PX4_ERR("DAA: Existing conflict with invalid idx.");
				maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::INVALID_INDEX);
				continue;
			}

			const uint8_t previous_conflict_level = _traffic_buffer[current_conflict_idx].conflict_level;

			if (!handle_existing_conflict(current_conflict, current_conflict_idx)) {
				continue; // Buffer not updated
			}

			conflict_info_s current_most_urgent_conflict{};
			const bool was_most_urgent = same_unique_id(_most_urgent_conflict.unique_id, current_conflict.unique_id);
			const bool is_current_most_urgent = find_most_urgent_conflict(current_most_urgent_conflict)
							    && same_unique_id(current_most_urgent_conflict.unique_id, current_conflict.unique_id);
			const bool level_change_requires_notification = (current_conflict.conflict_level != previous_conflict_level)
					&& (conflict_lvl_requires_warning(previous_conflict_level)
					    || conflict_lvl_requires_warning(current_conflict.conflict_level));

			// Known traffic, only notify if level changed. If most urgent, no need to notify, will be done in DAA status.
			if (level_change_requires_notification && !was_most_urgent && !is_current_most_urgent) {
				notify_existing_traffic(current_conflict, previous_conflict_level);
			}
		}

		buffer_updated = true;
	}

	return buffer_updated;
}

bool DetectAndAvoid::is_self_detection(const unique_id_s &unique_id) const
{
	switch (unique_id.encoding) {
	case detect_and_avoid_s::UNIQUE_ID_ENCODING_ICAO: {
			const int32_t own_icao = _vehicle_adsb_icao.get();

			if (own_icao >= 0 && static_cast<uint32_t>(unique_id.id) == static_cast<uint32_t>(own_icao)) {
				PX4_DEBUG("DAA: Received own main ICAO.");
				return true;
			}

			const int32_t own_icao_2 = _vehicle_adsb_icao_2.get();

			if (own_icao_2 >= 0 && static_cast<uint32_t>(unique_id.id) == static_cast<uint32_t>(own_icao_2)) {
				PX4_DEBUG("DAA: Received own secondary ICAO.");
				return true;
			}

			break;
		}

	case detect_and_avoid_s::UNIQUE_ID_ENCODING_ADSB_CALLSIGN: {

			// Extract the lower and upper 32 bits (first and last 4 characters respectively)
			const uint32_t lower = static_cast<uint32_t>(unique_id.id & 0xFFFFFFFF);
			const uint32_t upper = static_cast<uint32_t>((unique_id.id >> 32) & 0xFFFFFFFF);

			if (lower == static_cast<uint32_t>(_vehicle_adsb_callsign_1.get()) &&
			    upper == static_cast<uint32_t>(_vehicle_adsb_callsign_2.get())) {
				PX4_DEBUG("DAA: Received own Callsign.");
				return true;
			}

			break;
		}

	case detect_and_avoid_s::UNIQUE_ID_ENCODING_UAS_ID: {
#ifndef BOARD_HAS_NO_UUID
			px4_guid_t px4_guid {};

			if (board_get_px4_guid(px4_guid) != PX4_GUID_BYTE_LENGTH) {
				PX4_DEBUG("DAA: Failed to get own UAS ID.");
				return false;
			}

			if (unique_id.id == last_uas_id_bytes_to_uint64(px4_guid)) {
				PX4_DEBUG("DAA: Received own UAS ID.");
				return true;
			}

#endif

			break;
		}

	default:
		break;
	}

	return false;
}

bool DetectAndAvoid::get_unique_id(const transponder_report_s &report, unique_id_s &unique_id) const
{
	if (is_icao_valid(report.icao_address)) {
		PX4_DEBUG("DAA: Unique ID encoding: ICAO.");
		unique_id.id = static_cast<uint64_t>(report.icao_address);
		unique_id.encoding = detect_and_avoid_s::UNIQUE_ID_ENCODING_ICAO;
		return true;
	}

	if (is_callsign_valid(report.flags)) {
		PX4_DEBUG("DAA: Unique ID encoding: Callsign.");
		unique_id.id = callsign_to_uint64(report.callsign);
		unique_id.encoding = detect_and_avoid_s::UNIQUE_ID_ENCODING_ADSB_CALLSIGN;

		if (!unique_id.id) {
			PX4_DEBUG("DAA: Failed to convert callsign to uint64.");

		} else {
			return true;
		}
	}

	if (is_uas_id_valid(report.uas_id)) {
		PX4_DEBUG("DAA: Unique ID encoding: UAS id.");
		unique_id.id = last_uas_id_bytes_to_uint64(report.uas_id);
		unique_id.encoding = detect_and_avoid_s::UNIQUE_ID_ENCODING_UAS_ID;

		if (!unique_id.id) {
			PX4_DEBUG("DAA: Failed to convert uas_id to uint64.");
			return false;

		} else {
			return true;
		}
	}

	return false;
}

bool DetectAndAvoid::is_uas_id_valid(const uint8_t uas_id[PX4_GUID_BYTE_LENGTH]) const
{
	if (uas_id == nullptr) {
		return false;
	}

	for (int i = 0; i < PX4_GUID_BYTE_LENGTH; ++i) {
		if (uas_id[i] != 0) {
			return true;
		}
	}

	return false;
};

void DetectAndAvoid::convert_unique_id_to_string(const unique_id_s &unique_id, char *buffer, size_t buffer_size) const
{
	if (buffer == nullptr || buffer_size == 0) { return; }

	memset(buffer, 0, buffer_size); // Clear buffer

	switch (unique_id.encoding) {
	case detect_and_avoid_s::UNIQUE_ID_ENCODING_ICAO: {
			convert_icao_uint32_to_hex_str(unique_id.id, buffer, buffer_size);
			break;
		}

	case detect_and_avoid_s::UNIQUE_ID_ENCODING_ADSB_CALLSIGN: {
			convert_uint64_callsign_to_str(unique_id.id, buffer);
			break;
		}

	case detect_and_avoid_s::UNIQUE_ID_ENCODING_UAS_ID: {
			convert_uas_id_uint64_to_str(unique_id.id, buffer);
			break;
		}

	default:
		snprintf(buffer, buffer_size, "Unknown ID.");
		break;
	}
}

bool DetectAndAvoid::is_null_terminated(const char *array, size_t max_length)
{
	if (array == nullptr) {
		return false;
	}

	for (size_t i = 0; i < max_length; ++i) {
		if (array[i] == '\0') {
			return true;
		}
	}

	return false;
}

// Converts a callsign to a uint64_t
uint64_t DetectAndAvoid::callsign_to_uint64(const char callsign[CALLSIGN_LENGTH])
{
	if (!is_null_terminated(callsign, CALLSIGN_LENGTH)) {
		return 0;
	}

	uint64_t result = 0;

	for (int i = 0; i < ID_ENCODING_NB_BYTES && callsign[i] != '\0'; ++i) {
		result |= (static_cast<uint64_t>(static_cast<uint8_t>(callsign[i])) << (i * 8));
	}

	return result;
}

// Converts a uint64_t back to a callsign
void DetectAndAvoid::convert_uint64_callsign_to_str(uint64_t value, char callsign[CALLSIGN_LENGTH])
{
	const int max_chars = CALLSIGN_LENGTH - 1;

	if (value == 0) {
		// If value is zero, fill the string with '0' characters up to max_chars
		for (int i = 0; i < max_chars; ++i) {
			callsign[i] = '0'; // Note: '0' character, not null terminator
		}

	} else {

		for (int i = 0; i < max_chars; ++i) {
			char c = (value >> (i * 8)) & 0xFF;
			callsign[i] = c;

			if (c == 0) {
				break; // Stop if we hit a null character
			}
		}
	}

	// Ensure null-termination. This also handles the case where the loop did not run.
	callsign[max_chars] = '\0';
}


uint64_t DetectAndAvoid::last_uas_id_bytes_to_uint64(const uint8_t uas_id[PX4_GUID_BYTE_LENGTH])
{
	if (uas_id == nullptr) {
		return 0;
	}

	// Reset the integer ID
	uint64_t uas_id_int = 0;

	// Convert the last ID_ENCODING_NB_BYTES bytes into a uint64_t
	for (int i = 0; i < ID_ENCODING_NB_BYTES; ++i) {
		uas_id_int |= static_cast<uint64_t>(uas_id[PX4_GUID_BYTE_LENGTH - ID_ENCODING_NB_BYTES + i]) << (i * 8);
	}

	return uas_id_int;
}

void DetectAndAvoid::uint64_to_last_uas_id_bytes(const uint64_t uas_id_int, uint8_t uas_id[ID_ENCODING_NB_BYTES])
{
	for (int i = 0; i < ID_ENCODING_NB_BYTES; ++i) {
		uas_id[i] = (uas_id_int >> (i * 8)) & 0xFF;
	}
}

void DetectAndAvoid::convert_uas_id_uint64_to_str(const uint64_t uas_id_int, char uas_id_char_arr[UTM_GUID_MSG_LENGTH])
{
	if (uas_id_char_arr == nullptr) {
		return;
	}

	if (uas_id_int == 0) {
		// Handle the zero case: fill with '0' characters to represent zero in hexadecimal
		for (int i = 0; i < UTM_GUID_MSG_LENGTH - 1; ++i) {
			uas_id_char_arr[i] = '0';
		}

	} else {

		// Revert last_uas_id_bytes_to_uint64
		uint8_t uas_id[ID_ENCODING_NB_BYTES];
		uint64_to_last_uas_id_bytes(uas_id_int, uas_id);

		// Convert the last reduced_uas_id_length bytes of the UAS_id byte array to a char array for User Warning
		const int reduced_uas_id_length = (UTM_GUID_MSG_LENGTH - 1) / 2;

		for (int i = 0; i < reduced_uas_id_length; ++i) {
			// Ensure we don't write beyond the buffer. Leave space for null terminator.
			if ((i * 2) + 2 < UTM_GUID_MSG_LENGTH) {
				snprintf(&uas_id_char_arr[i * 2], UTM_GUID_MSG_LENGTH - (i * 2), "%02x", uas_id[i]);
			}
		}
	}

	// Ensure the string is null-terminated
	uas_id_char_arr[UTM_GUID_MSG_LENGTH - 1] = '\0';
}

void DetectAndAvoid::convert_icao_uint32_to_hex_str(uint64_t value, char *buffer, size_t buffer_size)
{
	// Ensure the buffer is large enough for 6 hex digits plus the null terminator.
	if (buffer_size < ICAO_LENGTH) {
		return;
	}

	const uint32_t icao_address = static_cast<uint32_t>(value & 0xFFFFFFu);
	snprintf(buffer, buffer_size, "%06" PRIX32, icao_address);
}

bool DetectAndAvoid::analyse_transponder_report(transponder_report_s &transponder_report,
		detect_and_avoid_s &daa_output)
{
	if (!uav_pose_valid_and_updated()) {
		return false;
	}

	if (!PX4_ISFINITE(transponder_report.lat) || !PX4_ISFINITE(transponder_report.lon)
	    || !PX4_ISFINITE(transponder_report.altitude)) {
		PX4_DEBUG("DAA: Invalid traffic pose");
		return false;
	}

	// Process uav pose
	const matrix::Vector2d uav_lat_lon(_navigator->get_global_position()->lat, _navigator->get_global_position()->lon);
	const float uav_alt = _navigator->get_global_position()->alt;
	const vehicle_local_position_s &local_position = *_navigator->get_local_position();
	matrix::Vector3f uav_vel_NED(local_position.vx, local_position.vy, local_position.vz);

	// Set infinite velocities to zero to at least detect the fixed-size boundaries in the F3442
	if (!PX4_ISFINITE(uav_vel_NED(0))) {
		uav_vel_NED(0) = 0.f;
	}

	if (!PX4_ISFINITE(uav_vel_NED(1))) {
		uav_vel_NED(1) = 0.f;
	}

	if (!PX4_ISFINITE(uav_vel_NED(2))) {
		uav_vel_NED(2) = 0.f;
	}

	// Course over ground from the sanitized horizontal NED velocity.
	const float uav_heading = atan2f(uav_vel_NED(1), uav_vel_NED(0));

	// Default to zero velocity if vel not valid PX4_ADSB_FLAGS_VALID_VELOCITY
	if (!(transponder_report.flags & transponder_report_s::PX4_ADSB_FLAGS_VALID_VELOCITY)) {
		transponder_report.ver_velocity = 0.f;
		transponder_report.hor_velocity = 0.f;
	}

	// Over-write transponder vertical velocity if requested
	if (_param_daa_en_dflt_vel.get()) {
		// If velocity is zero, assume positive velocity i.e. aircraft going up
		const float velocity_sign = (transponder_report.ver_velocity >= 0) ? 1.f : -1.f;
		transponder_report.ver_velocity = velocity_sign * _param_daa_dflt_vel.get();
	}

	return _adsb_traffic.handle_traffic(uav_lat_lon, uav_alt, uav_heading, uav_vel_NED, transponder_report, daa_output);
}

bool DetectAndAvoid::uav_pose_valid_and_updated() const
{
	const vehicle_global_position_s &global_position = *_navigator->get_global_position();

	if (!PX4_ISFINITE(global_position.lat) || !PX4_ISFINITE(global_position.lon) || !PX4_ISFINITE(global_position.alt)) {
		PX4_DEBUG("DAA: invalid global pose");
		return false;
	}

	if (global_position.timestamp == 0 || hrt_elapsed_time(&global_position.timestamp) > REMOVE_STALE_CONFLICTS_TIME) {
		PX4_DEBUG("DAA: stale global pose");
		return false;
	}

	const hrt_abstime local_position_timestamp = _navigator->get_local_position()->timestamp;

	if (local_position_timestamp == 0 || hrt_elapsed_time(&local_position_timestamp) > REMOVE_STALE_CONFLICTS_TIME) {
		PX4_DEBUG("DAA: stale local position");
		return false;
	}

	return true;
}


bool DetectAndAvoid::transponder_data_valid(const transponder_report_s &transponder_report) const
{
	if (!PX4_ISFINITE(transponder_report.lat) || !PX4_ISFINITE(transponder_report.lon)) {
		PX4_DEBUG("DAA: transponder data rejected, invalid lat/lon.");
		return false;
	}

	if (!PX4_ISFINITE(transponder_report.altitude)) {
		PX4_DEBUG("DAA: transponder data rejected, invalid altitude.");
		return false;
	}

	if (!transponder_flags_valid(transponder_report.flags)) {
		PX4_DEBUG("DAA: transponder data rejected, missing flags.");
		return false;
	}

	if (_active_daa_standard == detect_and_avoid_s::DAA_STANDARD_CROSSTRACK
	    && !PX4_ISFINITE(transponder_report.heading)) {
		PX4_DEBUG("DAA: transponder data rejected, invalid heading.");
		return false;
	}

	const hrt_abstime timeout_us = static_cast<hrt_abstime>(_param_daa_traff_tout.get()) * 1_s;

	if ((hrt_absolute_time() - transponder_report.timestamp) > timeout_us) {
		PX4_DEBUG("DAA: transponder data rejected, too old.");
		return false;
	}

	return true;
}

bool DetectAndAvoid::transponder_flags_valid(const uint16_t flags) const
{
	const uint8_t daa_standard = _active_daa_standard;
	uint16_t required_flags;

	switch (daa_standard) {
	case detect_and_avoid_s::DAA_STANDARD_CROSSTRACK: {

			required_flags = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS |
					 transponder_report_s::PX4_ADSB_FLAGS_VALID_HEADING |
					 transponder_report_s::PX4_ADSB_FLAGS_VALID_VELOCITY |
					 transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE;
			break;
		}

	case detect_and_avoid_s::DAA_STANDARD_F3442: {

			required_flags = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS |
					 transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE;
			break;
		}

	default: {
			PX4_ERR(" Invalid DAA standard, ignoring. ");
			return false;
		}
	}

	return ((flags & required_flags) == required_flags);
}

void DetectAndAvoid::process_daa_output(const detect_and_avoid_s &daa_output, const unique_id_s &unique_id,
					const uint64_t timestamp, conflict_info_s &current_conflict)
{
	current_conflict.unique_id = unique_id;
	current_conflict.latest_update_timestamp = timestamp;
	current_conflict.conflict_level = daa_output.conflict_level;
	current_conflict.aircraft_dist = hypotf(daa_output.aircraft_dist_hor, daa_output.aircraft_dist_vert);
}

// Return true if buffer changed
bool DetectAndAvoid::handle_existing_conflict(const conflict_info_s &current_conflict, const int current_conflict_idx)
{
	const uint8_t current_conflict_level = current_conflict.conflict_level;

	// If no more in conflict, remove from buffer and notify
	if (current_conflict_level == detect_and_avoid_s::DAA_CONFLICT_LVL_NONE) {
		PX4_DEBUG("DAA: Conflict avoided");
		conflict_info_s removed_conflict;

		if (!try_removing_conflict_from_buffer(current_conflict_idx, removed_conflict)) {
			PX4_ERR("DAA. conflict avoided, failed to remove from buffer");
			return false;
		}

		return true;
	}

	if (!try_updating_conflict_in_buffer(current_conflict_idx, current_conflict)) {
		PX4_ERR("DAA: failed to update traffic in buffer");
		maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::FAILED_UPDATE); // Notify if action requests it
		return false;
	}

	return true; // Existing conflict updated in buffer with new data
}

// Return true if buffer changed
bool DetectAndAvoid::handle_new_conflict(const conflict_info_s &current_conflict,
		const new_conflicts_pending_notif_s &new_conflicts_pending_notif)
{
	if (!is_buffer_full()) {
		if (!try_adding_conflict_to_buffer(current_conflict)) {
			PX4_ERR("DAA: failed to add traffic in buffer");
			maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::FAILED_INCLUSION); // Notify if action requests it
			return false;
		}

		return true;
	}

	// If buffer is full, determine action based on conflict urgency
	conflict_info_s least_urgent_conflict;
	int least_urgent_conflict_idx;

	if (!get_least_urgent_conflict(least_urgent_conflict, least_urgent_conflict_idx)) {
		PX4_ERR("DAA. Buffer full, failed to get least urgent conflict. New conflict ignored.");
		maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::BUFFER_FULL); // Notify if action requests it
		return false;
	}

	// If new traffic is the least important, ignore it
	if (is_conflict_less_important(current_conflict, least_urgent_conflict)) {
		PX4_DEBUG("DAA: new conflict is least important conflict, ignoring.");
		maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::BUFFER_FULL); // Notify if action requests it
		return false;
	}

	// Remove conflict with lowest importance
	conflict_info_s removed_conflict;

	if (!try_removing_conflict_from_buffer(least_urgent_conflict_idx, removed_conflict)) {
		PX4_ERR("DAA: Buffer full and failed to remove conflict. New conflict ignored");
		maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::FAILED_REMOVAL); // Notify if action requests it
		return false;
	}

#if defined(DEBUG_BUILD)
	PX4_DEBUG("DAA: least urgent conflict removed from buffer.");
	debug_print_conflict_info(removed_conflict);
#endif

	// New conflicts are notified only after the full queue drain completes.
	// If a same-cycle provisional entry is displaced before that point, it was
	// never user-visible and should not emit a misleading removal warning.
	if (conflict_lvl_requires_warning(removed_conflict.conflict_level)
	    && !pending_new_conflict_notification_exists(removed_conflict.unique_id, new_conflicts_pending_notif)) {
		notify_traffic_removed(removed_conflict, REMOVE_BUFFER_CAUSE::BUFFER_FULL);
	}

	// Try adding conflict to buffer
	if (!try_adding_conflict_to_buffer(current_conflict)) {
		PX4_DEBUG("DAA: failed to add conflict despite clearing space in buffer, new conflict conflict ignored.");
		maybe_notify_ignored_traffic(current_conflict, IGNORE_TRAFFIC_CAUSE::FAILED_INCLUSION);
		return false;
	}

	return true; // New conflict successfully included in buffer
}

bool DetectAndAvoid::pending_new_conflict_notification_exists(const unique_id_s &target_unique_id,
		const new_conflicts_pending_notif_s &new_conflicts_pending_notif)
{
	for (const unique_id_s &pending_unique_id : new_conflicts_pending_notif) {
		if (same_unique_id(pending_unique_id, target_unique_id)) {
			return true;
		}
	}

	return false;
}

// Helper function for notifying about ignored traffic if necessary
void DetectAndAvoid::maybe_notify_ignored_traffic(const conflict_info_s &conflict, const IGNORE_TRAFFIC_CAUSE cause)
{
	if (must_notify(conflict.conflict_level, _time_last_traffic_ignored, IGNORED_TRAFFIC_NOTIF_TIME,
			conflict.conflict_level)) {
		notify_traffic_ignored(conflict, cause);
	}
}

bool DetectAndAvoid::find_most_urgent_conflict(conflict_info_s &most_urgent_conflict) const
{
	if (is_buffer_empty()) {
		return false;
	}

	const int most_urgent_conflict_idx = find_conflict_idx_in_buffer(DetectAndAvoid::is_conflict_more_important);

	// Validate index bounds
	if (!is_valid_buffer_idx(most_urgent_conflict_idx)) {
		PX4_ERR("DAA. Failed to get most urgent conflict");
		return false;
	}

	most_urgent_conflict = _traffic_buffer[most_urgent_conflict_idx];

	return true;
}

bool DetectAndAvoid::get_least_urgent_conflict(conflict_info_s &least_urgent_conflict, int &least_urgent_conflict_idx) const
{
	if (is_buffer_empty()) {
		return false;
	}

	least_urgent_conflict_idx = find_conflict_idx_in_buffer(DetectAndAvoid::is_conflict_less_important);

	// Validate index bounds
	if (!is_valid_buffer_idx(least_urgent_conflict_idx)) {
		PX4_ERR("DAA. Failed to get least urgent conflict");
		return false;
	}

	least_urgent_conflict = _traffic_buffer[least_urgent_conflict_idx];

	return true;
}

DAA_ACTION DetectAndAvoid::get_action_from_conflict_level(const uint8_t conflict_level) const
{
	if (conflict_level < detect_and_avoid_s::DAA_CONFLICT_LVL_LOW
	    || conflict_level > detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL) {
		return DAA_ACTION::DISABLED;
	}

	const auto get_direct_action = [this](const uint8_t level) {
		switch (level) {
		case detect_and_avoid_s::DAA_CONFLICT_LVL_LOW:
			return action_param_to_daa_action(_daa_lvl_low_action_param);

		case detect_and_avoid_s::DAA_CONFLICT_LVL_MEDIUM:
			return action_param_to_daa_action(_daa_lvl_med_action_param);

		case detect_and_avoid_s::DAA_CONFLICT_LVL_HIGH:
			return action_param_to_daa_action(_daa_lvl_high_action_param);

		case detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL:
			return action_param_to_daa_action(_daa_lvl_crit_action_param);

		default:
			return DAA_ACTION::DISABLED;
		}
	};

	if (_active_daa_standard != detect_and_avoid_s::DAA_STANDARD_F3442) {
		return action_param_to_daa_action(_nav_traff_avoid_mode, false);
	}

	// F3442 zones are nested from CRITICAL to LOW. If the action for the
	// breached zone is disabled, fall back to the next larger breached zone.
	for (int level = conflict_level; level >= detect_and_avoid_s::DAA_CONFLICT_LVL_LOW; --level) {
		const DAA_ACTION requested_action = get_direct_action(level);

		if (requested_action != DAA_ACTION::DISABLED) {
			return requested_action;
		}
	}

	return DAA_ACTION::DISABLED;
}

DAA_ACTION DetectAndAvoid::action_param_to_daa_action(const int32_t action_param, const bool allow_terminate)
{
	switch (action_param) {
	case 0:
		return DAA_ACTION::DISABLED;

	case 1:
		return DAA_ACTION::WARN_ONLY;

	case 2:
		return DAA_ACTION::RETURN_MODE;

	case 3:
		return DAA_ACTION::LAND_MODE;

	case 4:
		return DAA_ACTION::POSITION_HOLD_MODE;

	case 5:
		return allow_terminate ? DAA_ACTION::TERMINATE : DAA_ACTION::DISABLED;

	default:
		return DAA_ACTION::DISABLED;
	}
}

void DetectAndAvoid::publish_action_command(const DAA_ACTION requested_action)
{
	vehicle_command_s vcmd = {};

	switch (requested_action) {
	case DAA_ACTION::DISABLED:
	case DAA_ACTION::WARN_ONLY: {
			// No action early return
			return;
		}

	case DAA_ACTION::POSITION_HOLD_MODE: {
			vcmd.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
			vcmd.param1 = 1;
			vcmd.param2 = PX4_CUSTOM_MAIN_MODE_AUTO;
			vcmd.param3 = PX4_CUSTOM_SUB_MODE_AUTO_LOITER;
			break;
		}

	case DAA_ACTION::RETURN_MODE: {
			_navigator->get_rtl()->set_return_alt_min(true);
			vcmd.command = vehicle_command_s::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH;
			break;
		}

	case DAA_ACTION::LAND_MODE: {
			vcmd.command = vehicle_command_s::VEHICLE_CMD_NAV_LAND;
			break;
		}

	case DAA_ACTION::TERMINATE: {
			vcmd.param1 = 1;
			vcmd.command = vehicle_command_s::VEHICLE_CMD_DO_FLIGHTTERMINATION;
			break;
		}

	default:
		break;
	}

	_navigator->publish_vehicle_command(vcmd);
}

DAA_ACTION DetectAndAvoid::nav_state_to_equivalent_daa_action(const uint8_t nav_state) const
{
	// Init to the highest priority action, so no action will be triggered automatically by DAA if nav state unknown.
	DAA_ACTION return_action = DAA_ACTION::MAX_ACTION_VALUE;

	switch (nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_FOLLOW_TARGET:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF: {
			return_action = DAA_ACTION::DISABLED;
			break;
		}

	case vehicle_status_s::NAVIGATION_STATE_ORBIT:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER: {
			return_action = DAA_ACTION::POSITION_HOLD_MODE;
			break;
		}

	case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL: {
			return_action = DAA_ACTION::RETURN_MODE;
			break;
		}

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_DESCEND:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND:

	// manual modes overwritten by terminate
	case vehicle_status_s::NAVIGATION_STATE_MANUAL:
	case vehicle_status_s::NAVIGATION_STATE_ALTCTL:
	case vehicle_status_s::NAVIGATION_STATE_POSCTL:
	case vehicle_status_s::NAVIGATION_STATE_ACRO:
	case vehicle_status_s::NAVIGATION_STATE_STAB: {
			return_action = DAA_ACTION::LAND_MODE;
			break;
		}

	case vehicle_status_s::NAVIGATION_STATE_TERMINATION: {
			return_action = DAA_ACTION::TERMINATE;
			break;
		}

	// OFFBOARD special handling, responsibility is given to offboard
	case vehicle_status_s::NAVIGATION_STATE_OFFBOARD: {
			return_action = DAA_ACTION::MAX_ACTION_VALUE;
			break;
		}

	default:
		break;
	}

	return return_action;
}

bool DetectAndAvoid::stale_conflicts_removed()
{
	int nb_conflicts_removed = 0;
	const hrt_abstime timeout_us = static_cast<hrt_abstime>(_param_daa_traff_tout.get()) * 1_s;

	// Iterate from the end of the array to the beginning as the remove function shifts subsequent elements left
	for (int idx = (static_cast<int>(_traffic_buffer.size()) - 1); idx >= 0; --idx) {

		// Validate index
		if (!is_valid_buffer_idx(idx)) {
			PX4_ERR("DAA: removing stale conflicts, invalid idx.");
			continue;
		}

		// Remove stale conflict
		if ((hrt_absolute_time() - _traffic_buffer[idx].latest_update_timestamp) > timeout_us) {

			// Remove conflict from buffer and notify if necessary. Call should never fail
			conflict_info_s removed_conflict;

			if (!try_removing_conflict_from_buffer(idx, removed_conflict)) {
				PX4_ERR("DAA. Failed to remove stale conflict from buffer");

			} else {

#if defined(DEBUG_BUILD)
				PX4_DEBUG("DAA: removed stale conflict.");
				debug_print_conflict_info(removed_conflict);
#endif

				// Notify removed conflict
				if (conflict_lvl_requires_warning(removed_conflict.conflict_level)) {
					notify_traffic_removed(removed_conflict, REMOVE_BUFFER_CAUSE::STALE_CONFLICT);
				}

				nb_conflicts_removed++;
			}
		}
	}

	if (nb_conflicts_removed > 0) {
		PX4_DEBUG("DAA: removed %.d stale conflicts from buffer", nb_conflicts_removed);
	}

	return nb_conflicts_removed > 0;
}

bool DetectAndAvoid::try_updating_conflict_in_buffer(const int conflict_idx, const conflict_info_s &conflict)
{

	if (is_buffer_empty()) {
		PX4_ERR("DAA: Failed buffer update, empty buffer");
		return false;
	}

	// Validate index bounds
	if (!is_valid_buffer_idx(conflict_idx)) {
		PX4_ERR("DAA: Failed buffer update, invalid idx.");
		return false;
	}

	_traffic_buffer[conflict_idx] = conflict;

	return true;

}

bool DetectAndAvoid::try_removing_conflict_from_buffer(const int conflict_idx, conflict_info_s &removed_conflict)
{

	if (is_buffer_empty()) {
		PX4_ERR("DAA. Failed buffer conflict removal, empty buffer.");
		return false;
	}

	// Validate index bounds
	if (!is_valid_buffer_idx(conflict_idx)) {
		PX4_ERR("DAA. Failed buffer conflict removal, invalid idx.");
		return false;
	}

	// Output removed conflict for notification
	removed_conflict = _traffic_buffer[conflict_idx];

	_traffic_buffer.remove(conflict_idx);

	return true;

}

bool DetectAndAvoid::try_adding_conflict_to_buffer(const conflict_info_s &conflict)
{

	if (is_buffer_full()) {
		PX4_ERR("DAA. Trying to add conflict to full buffer");
		return false;
	}

	_traffic_buffer.push_back(conflict);

	return true;

}

int DetectAndAvoid::find_unique_id_in_buffer(const unique_id_s &target_unique_id) const
{

	for (uint8_t i = 0; i < _traffic_buffer.size(); i++) {
		if (same_unique_id(_traffic_buffer[i].unique_id, target_unique_id)) {
			return i;
		}
	}

	return -1;
}

bool DetectAndAvoid::is_conflict_less_important(const conflict_info_s &new_conflict,
		const conflict_info_s &base_conflict)
{

	// Rules to determine conflict priority
	if (new_conflict.conflict_level != base_conflict.conflict_level) {
		return new_conflict.conflict_level < base_conflict.conflict_level;
	}

	// Use distance to aircraft for conflicts with similar conflict level
	return new_conflict.aircraft_dist > base_conflict.aircraft_dist;
}

bool DetectAndAvoid::is_conflict_more_important(const conflict_info_s &new_conflict,
		const conflict_info_s &base_conflict)
{
	return (!is_conflict_less_important(new_conflict, base_conflict));
}

bool DetectAndAvoid::same_unique_id(const unique_id_s &lhs, const unique_id_s &rhs)
{
	return lhs.encoding == rhs.encoding && lhs.id == rhs.id;
}

// Returns the best matching conflict index according to comp_func, or -1 if the buffer is empty.
int DetectAndAvoid::find_conflict_idx_in_buffer(bool (*comp_func)(const conflict_info_s &, const conflict_info_s &)) const
{
	const int buff_size = static_cast<int>(_traffic_buffer.size());

	if (buff_size == 0) { return -1; } // Early return if buffer is empty

	if (buff_size == 1) { return 0; } // Early return if only one element

	int bestIndex = 0;

	for (int i = 1; i < buff_size; ++i) {
		if (comp_func(_traffic_buffer[i], _traffic_buffer[bestIndex])) {
			bestIndex = i;
		}
	}

	return bestIndex;
}
