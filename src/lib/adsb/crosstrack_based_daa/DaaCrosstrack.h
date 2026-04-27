/***************************************************************************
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
 * @file DaaCrosstrack.h
 *
 * Helper class to do detect and avoid based on crosstrack distance.
 *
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


static constexpr float TRAFFIC_TO_UAV_DISTANCE_EXTENSION{1000.0f};

class DaaCrosstrack : public ModuleParams, public DaaTemplateClass
{

public:
	DaaCrosstrack();
	~DaaCrosstrack() override = default;

	virtual uint8_t calculate_daa_stats(const aircraft_state_s &uav_state, const aircraft_state_s &traffic_state,
					    daa_stats_s &daa_stats) override;

	bool try_setting_params();

	bool try_setting_crosstrack_separation(const float separation);
	bool try_setting_vertical_separation(const float separation);
	bool try_setting_collision_time_threshold(const float time);

private:

	float _crosstrack_separation{500};
	float _vertical_separation{500};
	int _collision_time_threshold{60};

	void updateParams() override;

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::NAV_TRAFF_A_VER>) _param_nav_traff_a_ver,
		(ParamFloat<px4::params::NAV_TRAFF_A_HOR>) _param_nav_traff_a_hor,
		(ParamInt<px4::params::NAV_TRAFF_COLL_T>) _param_nav_traff_coll_t
	)

};
