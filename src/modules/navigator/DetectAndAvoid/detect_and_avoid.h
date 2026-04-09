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
 * @file detect_and_avoid.h
 *
 * Helper class to do detect and avoid traffic
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include "../mission_block.h"

#include <pthread.h>

#include <matrix/math.hpp>
#include <lib/geo/geo.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/detect_and_avoid.h>
#include <uORB/topics/detect_and_avoid_most_urgent.h>
#include <lib/adsb/AdsbConflict.h>
#include <uORB/topics/transponder_report.h>
#include <uORB/topics/vehicle_command.h>
#include <commander/px4_custom_mode.h>
#include <uORB/topics/parameter_update.h>

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>

#include <systemlib/mavlink_log.h>
#include <px4_platform_common/events.h>

#include <px4_platform_common/board_common.h>
#include <px4_platform_common/time.h>

#include <containers/Array.hpp>

using namespace time_literals;

#define MAX_LOG_MSG_SIZE 128

static constexpr uint8_t ID_ENCODING_NB_BYTES{8}; // Max 8.
static constexpr uint8_t UTM_GUID_MSG_LENGTH{11}; // Number of chars used to display uas id: 10 + Null terminated. Max: 17 = 16 + null
static constexpr uint8_t CALLSIGN_LENGTH{9};	// 8 + Null terminated
static constexpr uint8_t ICAO_LENGTH{7};	// 6 + Null terminated
static constexpr uint8_t DAA_MAX_TRAFFIC{5};
static constexpr uint64_t IGNORED_TRAFFIC_NOTIF_TIME{2_s};
static constexpr uint64_t REMOVE_STALE_CONFLICTS_TIME{2_s};

// Internal action priority order used for escalation comparisons.
// User-facing parameter values are translated separately so DAA_LVL_*_ACT can
// share the NAV_TRAFF_AVOID convention without changing the priority ladder.
enum class DAA_ACTION {
	DISABLED = 0,
	WARN_ONLY = 1,
	POSITION_HOLD_MODE = 2,
	RETURN_MODE = 3,
	LAND_MODE = 4,
	TERMINATE = 5,
	MAX_ACTION_VALUE = 6
};

enum class REMOVE_BUFFER_CAUSE {
	STALE_CONFLICT = 0,
	BUFFER_FULL = 1
};

enum class NOTIFY_LANDED_ACT_CAUSE {
	CONFLICT_AND_ARMED = 0,
	CONFLICT_AND_DISARMED = 1
};

enum class IGNORE_TRAFFIC_CAUSE {
	BUFFER_FULL = 0,
	FAILED_UPDATE = 1,
	FAILED_REMOVAL = 2,
	FAILED_INCLUSION = 3,
	FAILED_TO_GET_LVL = 4,
	INVALID_INDEX = 5
};

struct unique_id_s {
	uint64_t id{0};
	uint8_t encoding{detect_and_avoid_s::UNIQUE_ID_ENCODING_ICAO};
};

struct conflict_info_s {
	unique_id_s unique_id;
	hrt_abstime latest_update_timestamp;
	uint8_t conflict_level;
	float aircraft_dist; // Distance to aircraft = sqrtf(dist_hor^2 + dist_vert^2)
};

class DetectAndAvoid : public MissionBlock, public ModuleParams
{
public:
	DetectAndAvoid(Navigator *navigator);
	~DetectAndAvoid() override = default;

	void on_activation() override;
	void on_active() override;
	void on_inactivation() override;
	void reset();
	bool is_activated() const { return _is_activated;};

	void updateParams() override;

	// Fake traffic scripts used for manual DAA validation from the navigator shell.
	enum FAKE_TRAFF_MODE : uint8_t {
		UNIQUE_IDS = 0,
		ESCALATION = 1,
		SPAM_SAME = 2,
		SPAM_NEW = 3,
		FLAGS = 4,
		QUEUE_FILL = 5
	};

	/* Unique ID conversion */
	static uint64_t callsign_to_uint64(const char callsign[CALLSIGN_LENGTH]);
	static uint64_t last_uas_id_bytes_to_uint64(const uint8_t uas_id[PX4_GUID_BYTE_LENGTH]);
	static void uint64_to_last_uas_id_bytes(const uint64_t uas_id_int, uint8_t uas_id[ID_ENCODING_NB_BYTES]);
	static void convert_uint64_callsign_to_str(uint64_t value, char callsign[CALLSIGN_LENGTH]);
	static void convert_icao_uint32_to_hex_str(uint64_t value, char *buffer, size_t buffer_size);
	bool is_self_detection(const unique_id_s &unique_id) const;
	bool get_unique_id(const transponder_report_s &report, unique_id_s &unique_id) const;

	/* Actions */
	bool eval_conflict_escalation_action(const DAA_ACTION requested_action) const; // Public for F_TESTs
	bool conflict_lvl_requires_action(const uint8_t conflict_level) const;

	/*
	 * Fake traffic
	 * `run_fake_traffic()` only arms a deterministic script. The current ownship
	 * latitude, longitude, and altitude are snapshotted once and reused for the
	 * full script so the synthetic traffic stays anchored to a fixed test origin.
	 */
	void run_fake_traffic(FAKE_TRAFF_MODE mode, double lat_uav, double lon_uav, float alt_uav);
	void stop_fake_traffic();

	void fake_traffic(uint32_t icao_address, const char *const callsign, float distance, float direction = 0,
			  float traffic_heading = 0,
			  float altitude_diff = 10,
			  float hor_velocity = 100, float ver_velocity = 10, int emitter_type = 1, double lat_uav = 45.35324098,
			  double lon_uav = 6.446453,
			  float alt_uav = 300, uint16_t flags = 63);

	void get_most_urgent_conflict(conflict_info_s &conflict) const {conflict = _most_urgent_conflict;};


protected:
	px4::Array<conflict_info_s, DAA_MAX_TRAFFIC> _traffic_buffer{};

private:
	using new_conflicts_pending_notif_s = px4::Array<unique_id_s, transponder_report_s::ORB_QUEUE_LENGTH>;

	struct fake_traffic_origin_s {
		double lat{0.0};
		double lon{0.0};
		float alt{0.f};
	};

	struct fake_traffic_state_s {
		// True while a shell-triggered fake traffic script is still being replayed.
		bool active{false};
		// Which deterministic scenario is currently being replayed.
		FAKE_TRAFF_MODE mode{FAKE_TRAFF_MODE::UNIQUE_IDS};
		// Index of the next scripted report to publish for the active mode.
		uint8_t next_step_idx{0};
		// Absolute time when the next scripted report may be published.
		hrt_abstime next_publish_at{0};
		// Fixed ownship origin captured when the script was armed.
		fake_traffic_origin_s origin{};

		void clear()
		{
			active = false;
			mode = FAKE_TRAFF_MODE::UNIQUE_IDS;
			next_step_idx = 0;
			next_publish_at = 0;
			origin = {};
		}
	};

	uORB::Publication<detect_and_avoid_s>		_detect_and_avoid_pub{ORB_ID(detect_and_avoid)};
	uORB::Publication<detect_and_avoid_most_urgent_s>		_detect_and_avoid_most_urgent_pub{ORB_ID(detect_and_avoid_most_urgent)};
	void publish_most_urgent_conflict();
	void clear_conflicts();

	/* Activation */
	void failed_activation();
	bool _is_activated{false};
	bool _daa_enabled{false};
	int32_t _daa_notif_state_s{20};

	/* Handle traffic buffer */
	bool try_removing_stale_conflicts();
	bool update_conflict_buffer(new_conflicts_pending_notif_s &new_conflicts_pending_notif);
	bool handle_existing_conflict(const conflict_info_s &current_conflict, const int current_conflict_idx);
	bool handle_new_conflict(const conflict_info_s &current_conflict, const new_conflicts_pending_notif_s &new_conflicts_pending_notif);
	bool stale_conflicts_removed();
	bool try_removing_conflict_from_buffer(const int conflict_idx, conflict_info_s &removed_conflict);
	bool try_adding_conflict_to_buffer(const conflict_info_s &conflict);
	bool try_updating_conflict_in_buffer(const int conflict_idx, const conflict_info_s &conflict);

	/* Handle conflict level */
	int find_conflict_idx_in_buffer(bool (*comp_func)(const conflict_info_s &, const conflict_info_s &)) const;
	static bool is_conflict_more_important(const conflict_info_s &new_conflict, const conflict_info_s &base_conflict);
	static bool is_conflict_less_important(const conflict_info_s &new_conflict, const conflict_info_s &base_conflict);
	bool find_most_urgent_conflict(conflict_info_s &most_urgent_conflict) const;
	bool get_least_urgent_conflict(conflict_info_s &least_urgent_conflict, int &least_urgent_idx) const;
	void update_most_urgent_conflict();
	void reset_most_urgent_conflict();
	conflict_info_s _most_urgent_conflict{};
	uint8_t _prev_most_urgent_conflict_level = detect_and_avoid_s::DAA_CONFLICT_LVL_NONE;

	/* Handle actions */
	void evaluate_and_publish_action();
	void publish_and_notify_action(const DAA_ACTION requested_action);


	void publish_action_command(const DAA_ACTION requested_action);
	DAA_ACTION get_action_from_conflict_level(const uint8_t conflict_level) const;
	DAA_ACTION nav_state_to_equivalent_daa_action(const uint8_t nav_state) const;
	DAA_ACTION _previous_action = DAA_ACTION::DISABLED;

	/* Process transponder data */
	uORB::Publication<transponder_report_s> _fake_traffic_pub{ORB_ID(transponder_report)};
	uORB::Subscription _traffic_sub{ORB_ID(transponder_report)};
	// The shell command and the navigator update loop can touch fake traffic state
	// from different threads, so protect the pending script with a mutex.
	pthread_mutex_t _fake_traffic_mutex = PTHREAD_MUTEX_INITIALIZER;
	fake_traffic_state_s _fake_traffic_state{};
	AdsbConflict _adsb_traffic;
	bool analyse_transponder_report(transponder_report_s &transponder_report, detect_and_avoid_s &daa_output);
	bool uav_pose_valid_and_updated() const;
	bool transponder_flags_valid(const uint16_t flags) const;
	bool transponder_data_valid(const transponder_report_s &transponder_report) const;
	void process_daa_output(const detect_and_avoid_s &daa_output, const unique_id_s &unique_id, const uint64_t timestamp,
				conflict_info_s &current_conflict);

	/* Timers to avoid spamming */
	hrt_abstime _time_last_buffer_clean{0};
	hrt_abstime _time_last_status_notif{0};
	hrt_abstime _time_last_traffic_ignored{0};
	hrt_abstime _time_last_landed_warning{0};

	/* Notifications */
	orb_advert_t _mavlink_log_pub{nullptr};
	void notify_if_needed(const new_conflicts_pending_notif_s &new_conflicts_pending_notif);
	bool must_notify(const uint8_t current_conflict_level, const hrt_abstime time_last_notified,
			 const hrt_abstime interval, const uint8_t previous_conflict_level = 0) const;
	void notify_new_action(const conflict_info_s &conflict_info, const DAA_ACTION action);
	void notify_action_on_ground(const NOTIFY_LANDED_ACT_CAUSE cause);
	void notify_daa_status(const conflict_info_s &conflict_info, const uint8_t previous_conflict_level,
			       bool new_and_main = false);
	void maybe_notify_ignored_traffic(const conflict_info_s &conflict, const IGNORE_TRAFFIC_CAUSE cause);
	void notify_traffic_ignored(const conflict_info_s &conflict_info, const IGNORE_TRAFFIC_CAUSE cause);
	void notify_traffic_removed(const conflict_info_s &conflict_info, const REMOVE_BUFFER_CAUSE cause);
	void notify_new_conflict(const conflict_info_s &conflict_info);
	void notify_existing_traffic(const conflict_info_s &conflict_info, const uint8_t previous_conflict_level);
	bool mavlink_log_conflict_by_level(const uint8_t conflict_level, const char message_buffer[MAX_LOG_MSG_SIZE],
					   events::Log &log_level);

	/* Helper functions */
	bool conflict_lvl_requires_warning(const uint8_t conflict_level) const;
	inline bool is_valid_buffer_idx(const int idx) const {return idx >= 0 && idx < static_cast<int>(_traffic_buffer.size());};
	inline bool is_buffer_empty() const {return _traffic_buffer.empty();};
	inline bool is_buffer_full() const {return static_cast<int>(_traffic_buffer.size()) >= DAA_MAX_TRAFFIC;};
	static inline bool is_icao_valid(const uint32_t icao) {return icao != 0;};
	static inline bool is_callsign_valid(const uint16_t flags) {return flags & transponder_report_s::PX4_ADSB_FLAGS_VALID_CALLSIGN;};
	bool is_uas_id_valid(const uint8_t uas_id[PX4_GUID_BYTE_LENGTH]) const;

	int find_unique_id_in_buffer(const unique_id_s &target_unique_id) const;
	bool has_elapsed(hrt_abstime &last_time, const hrt_abstime interval);
	void convert_unique_id_to_string(const unique_id_s &unique_id, char *buffer, size_t buffer_size) const;
	static void convert_uas_id_uint64_to_str(const uint64_t uas_id_int, char uas_id_char_arr[UTM_GUID_MSG_LENGTH]);
	static bool is_null_terminated(const char *array, size_t max_length);
	static bool same_unique_id(const unique_id_s &lhs, const unique_id_s &rhs);
	static bool pending_new_conflict_notification_exists(const unique_id_s &target_unique_id,
			const new_conflicts_pending_notif_s &new_conflicts_pending_notif);
	void process_fake_traffic();

	/* Debug functions */
#if defined(DEBUG_BUILD)
	void debug_print_transponder_report(const transponder_report_s &transponder_report);
	void debug_print_conflict_info(const conflict_info_s &conflict);
	void debug_print_buffer_status();
#endif

	/* Parameters */
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	void check_param_change();
	void update_runtime_control_params();
	static DAA_ACTION action_param_to_daa_action(int32_t action_param, bool allow_terminate = true);
	bool try_setting_lib_params() {return _adsb_traffic.try_updating_params();};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::DAA_EN>) _param_daa_en,
		(ParamFloat<px4::params::DAA_DFLT_VEL>) _param_daa_dflt_vel,
		(ParamInt<px4::params::DAA_EN_DFLT_VEL>) _param_daa_en_dflt_vel,
		(ParamInt<px4::params::DAA_STANDARD>) _param_daa_standard,
		(ParamInt<px4::params::DAA_NOTIF_STATE>) _param_daa_notif_state,
		(ParamInt<px4::params::DAA_TRAFF_TOUT>) _param_daa_traff_tout,
		(ParamInt<px4::params::DAA_LVL_LOW_ACT>) _param_daa_lvl_low_act,
		(ParamInt<px4::params::DAA_LVL_MED_ACT>) _param_daa_lvl_med_act,
		(ParamInt<px4::params::DAA_LVL_HIGH_ACT>) _param_daa_lvl_high_act,
		(ParamInt<px4::params::DAA_LVL_CRIT_ACT>) _param_daa_lvl_crit_act,
		(ParamInt<px4::params::NAV_TRAFF_AVOID>) _param_nav_traff_avoid,
		(ParamInt<px4::params::ADSB_ICAO_ID>)		_vehicle_adsb_icao,
		(ParamInt<px4::params::ADSB_ICAO_ID_2>)		_vehicle_adsb_icao_2,
		(ParamInt<px4::params::ADSB_CALLSIGN_1>)		_vehicle_adsb_callsign_1,
		(ParamInt<px4::params::ADSB_CALLSIGN_2>)		_vehicle_adsb_callsign_2


	)

	uint8_t _active_daa_standard{detect_and_avoid_s::DAA_STANDARD_F3442};
	int32_t _daa_lvl_low_action_param{1};
	int32_t _daa_lvl_med_action_param{1};
	int32_t _daa_lvl_high_action_param{1};
	int32_t _daa_lvl_crit_action_param{1};
	int32_t _nav_traff_avoid_mode{1};

};
