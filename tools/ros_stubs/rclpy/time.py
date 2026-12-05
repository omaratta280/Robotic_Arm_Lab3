class Duration:
    def __init__(self, nanoseconds=0):
        self.nanoseconds = nanoseconds


class Time:
    def __init__(self, seconds=0, nanoseconds=0):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)

    @classmethod
    def from_msg(cls, msg):
        return cls(nanoseconds=msg.sec * 1_000_000_000 + msg.nanosec)

    def __sub__(self, other):
        return Duration(self.nanoseconds - other.nanoseconds)
