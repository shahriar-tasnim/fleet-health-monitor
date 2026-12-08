# A robot claims a merge zone (one robot at a time), published on /fleet/zone_claims at 10 Hz.
string robot_id
string zone                     # node name of the zone, or empty for none
float64 since                   # when it claimed it (ROS time, s): first come, first served
