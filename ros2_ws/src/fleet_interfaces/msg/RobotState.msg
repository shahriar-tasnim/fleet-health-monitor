# One robot's line in the fleet summary.
string robot_id
string state                    # UNKNOWN, HEALTHY, DEGRADED, FAULTED or OFFLINE
string[] active_faults          # e.g. ["LOW_BATTERY"]
string[] latched_faults         # critical faults waiting for an operator
