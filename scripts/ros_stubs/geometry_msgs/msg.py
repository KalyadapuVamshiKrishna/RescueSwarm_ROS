class _P:
    def __init__(s): s.x = s.y = s.z = 0.0
class _Q:
    def __init__(s): s.w = 1.0
class _Pose:
    def __init__(s): s.position = _P(); s.orientation = _Q()
class _H:
    def __init__(s): s.frame_id = ''; s.stamp = None
class PoseStamped:
    def __init__(s): s.pose = _Pose(); s.header = _H()
