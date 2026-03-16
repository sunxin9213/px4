/***************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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
 * Helper class to do detect and avoid based on F3442 standard
 *
 * @author Jonas Perolini (RigiTech) <jonspero@me.com>
 */

#pragma once

#include "../DaaHelper.h"

#include <stdbool.h>
#include <stdint.h>
#include <matrix/math.hpp>

#include <lib/geo/geo.h>

#include <drivers/drv_hrt.h>
#include <uORB/topics/detect_and_avoid.h>
#include <px4_platform_common/module_params.h>


// Un comment for debugging without building debug mode
/*
#define DEBUG_BUILD
#undef PX4_DEBUG
#define PX4_DEBUG(FMT, ...) \
	__px4_log_modulename(_PX4_LOG_LEVEL_INFO, "\033[0;36m" FMT "\033[0m", ##__VA_ARGS__)

*/

enum class CONFLICT_TYPE {
	NONE = 0,
	NMAC = 1,
	WC = 2,
	AUG_NMAC = 3,
	AUG_WC = 4
};

class DaaF3442 : public ModuleParams, public DaaTemplateClass
{

public:
	DaaF3442();
	~DaaF3442() override = default;

	virtual uint8_t calculate_daa_stats(const aircraft_state_s &uav_state, const aircraft_state_s &traffic_state,
					    daa_stats_s &daa_stats) override;

	static bool is_in_bounds(const matrix::Vector2f &distance, const matrix::Vector2f &bounds);

	static void calculate_aircraft_conflict_volume(const matrix::Vector2f &base_bounds, const matrix::Vector2f &vel,
			const float latency, matrix::Vector2f &output_bounds);

	static void calculate_augmented_boundaries(const matrix::Vector2f &base_bounds,
			const matrix::Vector2f &uav_vel_hor_vert,
			const matrix::Vector2f &traffic_vel, const float latency, matrix::Vector2f &augmented_bounds);

	CONFLICT_TYPE calculate_conflict_type(const matrix::Vector2f &distance, const matrix::Vector2f &uav_vel_hor_vert,
					      const matrix::Vector2f &traffic_vel);

	uint8_t get_daa_conflict_level(CONFLICT_TYPE conflict_type);

	bool try_setting_params();

private:
	static matrix::Vector2f get_componentwise_max(const matrix::Vector2f &first, const matrix::Vector2f &second);
	static bool bounds_are_hierarchical(const matrix::Vector2f &smaller_bounds, const matrix::Vector2f &larger_bounds);

	void updateParams() override;

	matrix::Vector2f _nmac_bounds{153, 31};
	matrix::Vector2f _wc_bounds{610, 77};
	float _nmac_latency{33};
	float _wc_latency{33};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::F34_LVL_CRIT_RAD>) _param_f34_lvl_critical_rad,
		(ParamFloat<px4::params::F34_LVL_CRIT_HGT>) _param_f34_lvl_critical_hgt,
		(ParamFloat<px4::params::F34_LVL_HIGH_RAD>) _param_f34_lvl_high_rad,
		(ParamFloat<px4::params::F34_LVL_HIGH_HGT>) _param_f34_lvl_high_hgt,
		(ParamInt<px4::params::F34_LVL_MED_TIME>) _param_f34_lvl_medium_time,
		(ParamInt<px4::params::F34_LVL_LOW_TIME>) _param_f34_lvl_low_time
	)

};
