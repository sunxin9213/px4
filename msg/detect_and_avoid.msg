uint8 DAA_CONFLICT_LVL_NONE = 0
uint8 DAA_CONFLICT_LVL_LOW = 1
uint8 DAA_CONFLICT_LVL_MEDIUM = 2
uint8 DAA_CONFLICT_LVL_HIGH = 3
uint8 DAA_CONFLICT_LVL_CRITICAL = 4

uint8 DAA_STANDARD_CROSSTRACK = 0
uint8 DAA_STANDARD_F3442 = 1

uint8 UNIQUE_ID_ENCODING_ICAO = 0
uint8 UNIQUE_ID_ENCODING_ADSB_CALLSIGN = 1
uint8 UNIQUE_ID_ENCODING_UAS_ID = 2

uint64 timestamp		 # [microseconds] time since system start
uint64 unique_id         # [-] Unique ID obtained from ICAO < Callsign < Uas id (last 5 bytes)
uint8 unique_id_encoding # [-] Encoding namespace for unique_id

uint8 conflict_level    	    # [-] Conflict level of DAA system
float32 aircraft_dist_hor 	    # [m] [@frame NED] horizontal distance to the traffic aircraft in meters. The distance is signed for DAA_STANDARD_CROSSTRACK.
float32 aircraft_dist_vert 	    # [m] [@frame NED] vertical distance to the traffic aircraft in meters
float32 expected_min_dist_time 	# [s] Time of expected minimal distance between the aircrafts
