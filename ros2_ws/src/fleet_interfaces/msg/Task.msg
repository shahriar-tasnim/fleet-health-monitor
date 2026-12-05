# A job from the dispatcher to one robot.
string robot_id
string task_id      # O0001 = delivery order, C0001 = charge
string kind         # deliver | charge
string cargo        # e.g. "raw stock" (empty for charge)
string pickup       # station to load at (empty for charge)
string dropoff      # station to unload at, or the charging pad
