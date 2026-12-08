# One change, published on /fleet/events only when something changes.
builtin_interfaces/Time stamp
string robot_id
string old_state
string new_state
string fault                    # FaultType name, or empty for a plain state change
string detail                   # "raised", "cleared", "cleared by operator", "state change"
string zone                     # where the robot was (factory_map.zone), or "UNKNOWN"
