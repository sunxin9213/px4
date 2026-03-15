# Vision Target Estimator initial GNSS bias averaging status

uint64 timestamp           # [us] time since system start

float32[3] raw_bias        # [m] [@frame NED] current GNSS-vision bias sample
float32[3] filtered_bias   # [m] [@frame NED] low-pass filtered bias sample
float32 delta_norm         # [m] norm(raw_bias_k - raw_bias_k-1)
