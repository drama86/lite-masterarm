# stamp is snapshot publication time; ages refer to actual position measurements.
builtin_interfaces/Time stamp
string[] names
float64[] positions
float64[] sample_age_ms
bool[] valid
int16[] raw_speed
int16[] raw_current
uint32[] faults
# Master endpoint ownership (unused by the AD10 joint sampler).
bool control_claimed
string control_reason
