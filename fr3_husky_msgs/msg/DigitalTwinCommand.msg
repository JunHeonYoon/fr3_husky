# Real plant state and the final command written by the real controller in one
# update cycle. The arrays use joint_names ordering.
builtin_interfaces/Time stamp
uint64 cycle_id
uint64 monotonic_time_ns
string controller_name
string[] joint_names
float64[] position
float64[] velocity
float64[] measured_effort
float64[] commanded_effort
# FCI model-based estimate tau_ext_hat_filtered.  This is kept separate from
# commanded_effort so observer, actuator, and external-force effects remain
# identifiable in recorded datasets.
float64[] external_effort
