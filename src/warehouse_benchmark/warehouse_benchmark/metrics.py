"""ROS-independent geometry and sample accounting."""
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))


def world_to_map(x, y, heading, origin):
    ox, oy, a = origin
    dx, dy = x-ox, y-oy
    return (math.cos(a)*dx + math.sin(a)*dy,
            -math.sin(a)*dx + math.cos(a)*dy, wrap(heading-a))


def errors(estimate, truth):
    return math.hypot(estimate[0]-truth[0], estimate[1]-truth[1]), wrap(estimate[2]-truth[2])


class Accumulator:
    def __init__(self):
        self.path = 0.0
        self.previous = None
        self.positions = []
        self.headings = []
        self.samples = 0
        self.matched = 0

    def add(self, truth, estimate=None):
        if self.previous is not None:
            self.path += math.hypot(truth[0]-self.previous[0], truth[1]-self.previous[1])
        self.previous = truth
        self.samples += 1
        if estimate is not None:
            p, h = errors(estimate, truth)
            self.positions.append(p*p)
            self.headings.append(h*h)
            self.matched += 1

    def result(self):
        return dict(path_length_m=self.path, truth_samples=self.samples,
                    matched_samples=self.matched,
                    localization_coverage=self.matched/self.samples if self.samples else 0,
                    position_rmse_m=math.sqrt(sum(self.positions)/self.matched) if self.matched else None,
                    heading_rmse_rad=math.sqrt(sum(self.headings)/self.matched) if self.matched else None)


class CollisionEpisodes:
    """Count onset of any non-floor contact, rearm after 0.5 s without contact."""
    def __init__(self):
        self.last_contact = -math.inf
        self.count = 0

    def update(self, time, hit):
        if hit:
            if time-self.last_contact > 0.5:
                self.count += 1
            self.last_contact = time
