
uint8 UNIQUE_ID_ENCODING_ICAO = 0
uint8 UNIQUE_ID_ENCODING_ADSB_CALLSIGN = 1
uint8 UNIQUE_ID_ENCODING_UAS_ID = 2

uint64 timestamp         # [microseconds] time since system start
uint64 unique_id         # [-] Unique ID obtained from ICAO < Callsign < Uas id (last 5 bytes)
uint8 unique_id_encoding # [-] Encoding namespace for unique_id

bool has_action        # [-] True if the overall DAA system requires an action
uint8 conflict_level   # [-] Conflict level of DAA system
float32 aircraft_dist  # [m] Distance to conflict aricraft
