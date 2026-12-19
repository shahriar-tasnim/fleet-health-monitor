from builtin_interfaces.msg import Time


class Header:
    def __init__(self):
        self.stamp, self.frame_id = Time(), ""


class Point:
    def __init__(self):
        self.x = self.y = self.z = 0.0


class Quaternion:
    def __init__(self):
        self.w, self.x, self.y, self.z = 1.0, 0.0, 0.0, 0.0


class Pose:
    def __init__(self):
        self.position, self.orientation = Point(), Quaternion()


class PoseStamped:
    def __init__(self):
        self.header, self.pose = Header(), Pose()
