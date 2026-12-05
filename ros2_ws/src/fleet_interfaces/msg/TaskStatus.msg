# What a robot is doing, sent at 2 Hz and whenever it changes.
string robot_id
string task_id      # current job, or the last one finished
string state        # idle, to_pickup, loading, to_dropoff, unloading, to_charger, charging, leaving_dock
bool carrying
string cargo
string destination  # station or pad it is heading for
string plan_node    # lane node its next plan starts from
float32 battery_pct
