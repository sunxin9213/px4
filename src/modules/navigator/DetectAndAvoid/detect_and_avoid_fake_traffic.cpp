/****************************************************************************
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
 * @file detect_and_avoid_fake_traffic.cpp
 *
 * Generate synthetic traffic for manual Detect and Avoid testing
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "detect_and_avoid.h"

#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <fcntl.h>

#include <systemlib/err.h>
#include <systemlib/mavlink_log.h>

#include <uORB/uORB.h>


// Run cmd: navigator fake_traffic unique_ids
void DetectAndAvoid::fake_traffic_test_unique_ids(double &lat_uav, double &lon_uav, float &alt_uav)
{
	float initial_dist = 1500;
	float medium_dist = 800;
	float close_dist = 200;

	// Test ICAO: 6E9F7B --> 7249787
	fake_traffic(7249787, "6E9F7B", initial_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(1_s);

	fake_traffic(7249787, "6E9F7B", medium_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(1_s);

	fake_traffic(7249787, "6E9F7B", close_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(2_s);

	// Test no ICAO: must use callsign
	fake_traffic(0, "LX00777A", initial_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(1_s);

	fake_traffic(0, "LX00777A", medium_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(1_s);

	fake_traffic(0, "LX00777A", close_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(2_s);

	const uint16_t flags_callsign_not_valid = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_HEADING |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_VELOCITY |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE;

	// Uas id: Test no ICAO and Callsign but not valid
	fake_traffic(0, "NOCALL", initial_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav, flags_callsign_not_valid);

	px4_usleep(1_s);

	// Test no ICAO and no Callsign
	fake_traffic(0, "", medium_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

	px4_usleep(1_s);

	// Test no ICAO and no Callsign
	fake_traffic(0, "", close_dist, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav);

}

// Run cmd: navigator fake_traffic escalation
void DetectAndAvoid::fake_traffic_test_conflict_escalation(double &lat_uav, double &lon_uav, float &alt_uav)
{
	float distance = 3000;
	const float traffic_horizontal_vel = 50;

	for (int i = 0; i < 30; i++) {
		/* Approach from 2km up to 100m*/
		fake_traffic(10436515, "9F3FA3", distance, 1.0f, 0.0f, 0.0f, traffic_horizontal_vel, 0.0f,
			     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
			     alt_uav);
		distance -= 100;
		px4_usleep(1_s);
	}
}

// Run cmd: navigator fake_traffic spam_same
void DetectAndAvoid::fake_traffic_test_spam_same(double &lat_uav, double &lon_uav, float &alt_uav)
{

	float distance = 200;

	for (int i = 0; i < 40; i++) {
		fake_traffic(6420348, "61F77C", distance, 1.0f, 0.0f, 0.0f, 20.0f, 0.0f,
			     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
			     alt_uav);
		px4_usleep(100000);
	}
}

// Run cmd: navigator fake_traffic spam_new
void DetectAndAvoid::fake_traffic_test_spam_new(double &lat_uav, double &lon_uav, float &alt_uav)
{

	/*
		Random ICAOs generated from
		for (let i = 0; i < numberOfICAOs; i++) {
			let intvalue = Math.floor(Math.random() * 0xFFFFFF); // Generate random integer
			let icao2 = intvalue.toString(16).toUpperCase(); // Convert integer to hexadecimal string
			console.log(`${intvalue}, // ---> ${icao2}`);
		}
	*/

	const uint32_t icaos [30] {
		3673751, 	// ---> 380E97
		6813217, 	// ---> 67F621
		11329143, 	// ---> ACDE77
		4584054, 	// ---> 45F276
		3447055, 	// ---> 34990F
		15426008,	// ---> EB61D8
		10611378,	// ---> A1EAB2
		12971298,	// ---> C5ED22
		11728980,	// ---> B2F854
		14771352,	// ---> E16498
		12454089,	// ---> BE08C9
		15843460,	// ---> F1C084
		3939258, 	// ---> 3C1BBA
		22419, 		// ---> 5793
		4441416, 	// ---> 43C548
		9517833, 	// ---> 913B09
		3532421, 	// ---> 35E685
		8992977, 	// ---> 8938D1
		11338563,	// ---> AD0343
		4926782, 	// ---> 4B2D3E
		4784487, 	// ---> 490167
		11361472,	// ---> AD5CC0
		15537465,	// ---> ED1539
		13974302,	// ---> D53B1E
		3409909, 	// ---> 3407F5
		13797187,	// ---> D28743
		3921849, 	// ---> 3BD7B9
		1683141, 	// ---> 19AEC5
		15246232, 	// ---> E8A398
		2426589, 	// ---> 2506DD
	};

	for (int i = 0; i < 30; i++) {
		// Random distance between 100 and 1500m
		float distance = (float)(100 + (rand() % 1400));
		fake_traffic(icaos[i], "", distance, 1.0f, 0.0f, 0.0f, 20.0f, 0.0f,
			     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
			     alt_uav);
		px4_usleep(1_s);
	}
}

// Run cmd: navigator fake_traffic flags
void DetectAndAvoid::fake_traffic_test_invalid_flags(double &lat_uav, double &lon_uav, float &alt_uav)
{
	const uint16_t flags_velocity_not_valid = transponder_report_s::PX4_ADSB_FLAGS_VALID_COORDS |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_HEADING |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_ALTITUDE |
			transponder_report_s::PX4_ADSB_FLAGS_VALID_CALLSIGN;

	// Test no ICAO and no Callsign, no velocity flag, must use default
	fake_traffic(0, "L07NOVEL", 100, 1.0f, 0.0f, 0.0f, 100.0f, 10.0f,
		     transponder_report_s::ADSB_EMITTER_TYPE_LIGHT, lat_uav, lon_uav,
		     alt_uav, flags_velocity_not_valid);
}

void DetectAndAvoid::run_fake_traffic(const uint8_t mode, double &lat_uav, double &lon_uav,
				      float &alt_uav)
{

	switch (mode) {
	case FAKE_TRAFF_MODE::UNIQUE_IDS :
		PX4_DEBUG("---------------- FAKE TRAFFIC UNIQUE ID ----------- \n");
		fake_traffic_test_unique_ids(lat_uav, lon_uav, alt_uav);
		break;

	case FAKE_TRAFF_MODE::ESCALATION :
		PX4_DEBUG("---------------- FAKE TRAFFIC ESCALATION ----------- \n");
		fake_traffic_test_conflict_escalation(lat_uav, lon_uav, alt_uav);
		break;

	case FAKE_TRAFF_MODE::SPAM_SAME :
		PX4_DEBUG("---------------- FAKE TRAFFIC SPAM_SAME ----------- \n");
		fake_traffic_test_spam_same(lat_uav, lon_uav, alt_uav);
		break;

	case FAKE_TRAFF_MODE::SPAM_NEW :
		PX4_DEBUG("---------------- FAKE TRAFFIC SPAM_NEW ----------- \n");
		fake_traffic_test_spam_new(lat_uav, lon_uav, alt_uav);
		break;

	case FAKE_TRAFF_MODE::FLAGS :
		PX4_DEBUG("---------------- FAKE TRAFFIC FLAGS ----------- \n");
		fake_traffic_test_invalid_flags(lat_uav, lon_uav, alt_uav);
		break;

	default:
		PX4_ERR("Fake traffic unkown mode");
		break;
	}
}


void DetectAndAvoid::fake_traffic(uint32_t icao_address, const char *callsign, float distance, float direction,
				  float traffic_heading,
				  float altitude_diff, float hor_velocity, float ver_velocity, int emitter_type, double lat_uav,
				  double lon_uav,
				  float alt_uav,
				  uint16_t flags)
{
	double lat{0.0};
	double lon{0.0};

	waypoint_from_heading_and_distance(lat_uav, lon_uav, direction, distance, &lat,
					   &lon);
	float alt = alt_uav + altitude_diff;

	transponder_report_s tr{};

	tr.timestamp = hrt_absolute_time();
	tr.icao_address = icao_address;
	tr.lat = lat; // Latitude, expressed as degrees
	tr.lon = lon; // Longitude, expressed as degrees
	tr.altitude_type = 0;
	tr.altitude = alt;
	tr.heading = traffic_heading; //-atan2(vel_e, vel_n); // Course over ground in radians
	tr.hor_velocity	= hor_velocity; //sqrtf(vel_e * vel_e + vel_n * vel_n); // The horizontal velocity in m/s
	tr.ver_velocity = ver_velocity; //-vel_d; // The vertical velocity in m/s, positive is up
	strncpy(&tr.callsign[0], callsign, sizeof(tr.callsign) - 1);
	tr.callsign[sizeof(tr.callsign) - 1] = 0;
	tr.emitter_type = emitter_type; // Type from ADSB_EMITTER_TYPE enum
	tr.tslc = 2; // Time since last communication in seconds
	tr.flags = flags; // Flags to indicate various statuses including valid data fields
	tr.squawk = 6667;

#ifndef BOARD_HAS_NO_UUID
	px4_guid_t px4_guid {};

	if (board_get_px4_guid(px4_guid) == PX4_GUID_BYTE_LENGTH) {
		memcpy(tr.uas_id, px4_guid, sizeof(px4_guid_t));
		tr.uas_id[PX4_GUID_BYTE_LENGTH - 1] ^= 0x01;

	} else {
		for (int i = 0; i < PX4_GUID_BYTE_LENGTH; ++i) {
			tr.uas_id[i] = 0xe0 + i;
		}
	}

#else

	for (int i = 0; i < PX4_GUID_BYTE_LENGTH ; i++) {
		tr.uas_id[i] = 0xe0 + i;
	}

#endif /* BOARD_HAS_NO_UUID */

	PX4_DEBUG("Publish fake traffic");
	_fake_traffic_pub.publish(tr);

}
