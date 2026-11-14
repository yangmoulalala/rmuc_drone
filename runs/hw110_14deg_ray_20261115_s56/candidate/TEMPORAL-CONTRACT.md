# Temporal candidate

Raw input is 42 features. Call temporal_obs_encode with monotonic seconds to produce 142 inputs for this policy. The 2/4/8/16/32-step histories refer to 30 Hz physical time, not camera frame counts. Reset on every flight/session reset. This is not a drop-in policy.h replacement. Existing motor mapping, camera calibration and rates validation are still required.
