builtin_interfaces/Time stamp
string controller_name
string[] joint_names
uint32 sample_count
uint64 cumulative_samples_dropped
builtin_interfaces/Time[] sample_stamp
uint64[] cycle_id
uint64[] monotonic_time_ns
# Numeric arrays are sample-major: sample_index * len(joint_names) + joint_index.
float64[] position
float64[] velocity
float64[] measured_effort
float64[] commanded_effort
float64[] external_effort

# Joint-space reference actually consumed by the active controller.  These
# arrays use the same sample-major layout as position/velocity.  A false entry
# means that sample did not come from a controller exposing q_ref/qdot_ref;
# consumers must exclude it from reference-driven identification.
bool[] joint_reference_valid
float64[] desired_position
float64[] desired_velocity
