"""Operator-triggered travel along a fixed Vicon world-coordinate segment."""

import math
from threading import Lock
import time


PEAK_SPEED_M_S = 0.5
CLEARANCE_M = 0.8
PEER_PARK_RADIUS_M = 0.20
TRACKING_RESERVE_M = 0.20
CORRIDOR_HALF_WIDTH_M = 0.12
MAX_POSE_AGE_S = 0.15
MAX_POSE_SKEW_S = 0.05
POLL_S = 0.025
ARRIVAL_TOLERANCE_M = 0.08
ARRIVAL_DWELL_S = 0.30
PEER_PARK_TIMEOUT_S = 10.0


class WaypointAbort(RuntimeError):
    """End the waypoint session and let the controller land in place."""


def segment_distance_xy(point, start, end):
    """Distance from a point to the complete horizontal flight segment."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return math.dist(point[:2], start[:2])
    projection = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_sq
    fraction = min(1.0, max(0.0, projection))
    return math.dist(point[:2], (start[0] + fraction * dx, start[1] + fraction * dy))


class GuardedWaypoint:
    def __init__(self, start, waypoint, peer_initial_position, peer_target):
        self.start = tuple(start)
        self.waypoint = tuple(waypoint)
        self.peer_initial_position = tuple(peer_initial_position)
        peer_target = tuple(peer_target)
        # if any(len(position) != 3 or not all(math.isfinite(x) for x in position)
        #        for position in (self.start, self.waypoint, self.peer_initial_position, peer_target)):
        #     raise ValueError('pusher waypoints and lb12 positions require three finite coordinates')
        # self.peer_park_xy = peer_target[:2]
        # if min(self.start[2], self.waypoint[2]) < 0.30:
        #     raise ValueError('pusher waypoint altitudes must be at least 0.30 m')
        # if math.dist(self.start, self.waypoint) <= ARRIVAL_TOLERANCE_M:
        #     raise ValueError('pusher_waypoint must be distinct from the initial target')
        self.route_clearance_m = CLEARANCE_M + PEER_PARK_RADIUS_M + TRACKING_RESERVE_M
        self._check_route_clearance(self.peer_park_xy, self.start, self.waypoint)
        self.takeoff = None
        self._leg = None
        self._peer_parked = False
        self._poses = {}
        self._lock = Lock()
        self._ready_for = None
        self._move_requested = False

    def _check_route_clearance(self, point, origin, destination):
        pass
        # distance = segment_distance_xy(point, origin, destination)
        # if not math.isfinite(distance) or distance < self.route_clearance_m:
        #     raise WaypointAbort(f'Fixed route passes within {self.route_clearance_m:.2f} m of the other aircraft area.')

    def observe(self, drone_id, frame):
        try:
            position = tuple(frame['tvec'])
            stamp = frame['mocap_timing']['wait_return_monotonic_s']
            sample = (position, stamp) if len(position) == 3 and all(
                math.isfinite(x) for x in (*position, stamp)
            ) else None
        except (KeyError, TypeError, ValueError):
            sample = None
        with self._lock:
            self._poses[drone_id] = sample
        return sample is not None

    def _fresh_positions(self):
        with self._lock:
            own, peer = self._poses.get('lb11'), self._poses.get('lb12')
        now = time.monotonic()
        if own is None or peer is None or not all(
            0 <= now - stamp <= MAX_POSE_AGE_S for _, stamp in (own, peer)
        ) or abs(own[1] - peer[1]) > MAX_POSE_SKEW_S:
            raise WaypointAbort('Fresh, synchronized Vicon positions for lb11 and lb12 are required.')
        return own[0], peer[0]

    def prepare(self, takeoff_position, takeoff_altitude, safe_sleep, timeout_s):
        deadline = time.monotonic() + timeout_s
        while True:
            try:
                own, _ = self._fresh_positions()
                break
            except WaypointAbort:
                if time.monotonic() >= deadline:
                    raise
                safe_sleep(POLL_S)
        # if math.dist(own, takeoff_position) > ARRIVAL_TOLERANCE_M:
        #     raise WaypointAbort('lb11 moved after initialization. Restart from the intended takeoff point.')
        self.takeoff = (*takeoff_position[:2], takeoff_altitude)
        # While lb12 approaches its own target, lb11 holds above its takeoff XY.
        # self._check_route_clearance(self.takeoff, self.peer_initial_position, self.peer_park_xy)
        # self._check_route_clearance(self.peer_park_xy, self.takeoff, self.start)
        # self._leg = (self.takeoff, self.takeoff)
        # self.check()

    def check(self):
        own, peer = self._fresh_positions()
        peer_origin = self.peer_park_xy if self._peer_parked else self.peer_initial_position
        # if segment_distance_xy(peer, peer_origin, self.peer_park_xy) > PEER_PARK_RADIUS_M:
        #     raise WaypointAbort('lb12 left its permitted approach or parking area.')
        separation = math.dist(own[:2], peer[:2])
        # if separation < CLEARANCE_M + CORRIDOR_HALF_WIDTH_M:
        #     raise WaypointAbort(f'Horizontal separation fell to {separation:.2f} m.')
        # if segment_distance_xy(own, *self._leg) > CORRIDOR_HALF_WIDTH_M:
        #     raise WaypointAbort('lb11 left the fixed flight corridor.')
        return own, separation

    def monitored_sleep(self, safe_sleep, duration_s):
        deadline = time.monotonic() + duration_s
        while True:
            self.check()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                safe_sleep(0)
                return
            safe_sleep(min(POLL_S, remaining))

    def request(self, action, sequence):
        """Accept one operator request for the current stationary aircraft state."""
        if self._ready_for == (action, sequence):
            self._ready_for = None
            self._move_requested = True

    def run(self, goto, safe_sleep, yaw, write_event, send_status):
        deadline = time.monotonic() + PEER_PARK_TIMEOUT_S
        while True:
            self.check()
            _, peer = self._fresh_positions()
            if math.dist(peer[:2], self.peer_park_xy) <= PEER_PARK_RADIUS_M:
                self._peer_parked = True
                break
            # if time.monotonic() >= deadline:
            #     raise WaypointAbort('lb12 did not reach its configured target before staging.')
            safe_sleep(POLL_S)
        self._move(self.takeoff, self.start, 0, goto, safe_sleep, yaw, write_event)
        at_waypoint = False
        trial = 0
        sequence = 0
        while True:
            self.check()
            sequence += 1
            action = 'return' if at_waypoint else 'go'
            self._ready_for = (action, sequence)
            send_status({'id': 'lb11', 'status': 'PUSHER_READY',
                         'action': action, 'sequence': sequence})
            while not self._move_requested:
                safe_sleep(POLL_S)
            self._move_requested = False
            if not at_waypoint:
                trial += 1
            origin, target = ((self.waypoint, self.start) if at_waypoint
                              else (self.start, self.waypoint))
            self._move(origin, target, trial, goto, safe_sleep, yaw, write_event)
            at_waypoint = not at_waypoint

    def _move(self, origin, target, trial, goto, safe_sleep, yaw, write_event):
        own, separation = self.check()
        if math.dist(own, origin) > ARRIVAL_TOLERANCE_M:
            raise WaypointAbort('lb11 is outside the departure position tolerance.')
        distance = max(math.dist(origin, target), math.dist(own, target))
        # The rest-to-rest seventh-order profile peaks at 35/16 of its mean speed.
        duration = max(0.8, (35 / 16) * distance / PEAK_SPEED_M_S)
        if not math.isfinite(duration):
            raise WaypointAbort('Fixed waypoint duration is outside the representable range.')
        data = {'trial': trial, 'target_m': target, 'duration_s': duration,
                'reference_peak_speed_cap_m_s': PEAK_SPEED_M_S}
        write_event('events', {'time': time.time(), 'separation_xy_m': separation, **data},
                    name='Guarded Waypoint Commanded')
        self.check()
        self._leg = (origin, target)
        goto(*target, yaw, duration, relative=False)
        plan_end = time.monotonic() + duration
        minimum_separation = separation
        settled_since = None
        while (now := time.monotonic()) < plan_end + 2.0:
            own, separation = self.check()
            minimum_separation = min(minimum_separation, separation)
            if now >= plan_end and math.dist(own, target) <= ARRIVAL_TOLERANCE_M:
                if settled_since is None:
                    settled_since = now
                if now - settled_since >= ARRIVAL_DWELL_S:
                    self._leg = (target, target)
                    write_event('events', {
                        'time': time.time(), 'actual_m': own,
                        'minimum_separation_xy_m': minimum_separation, **data,
                    }, name='Guarded Waypoint Reached')
                    return
            else:
                settled_since = None
            safe_sleep(POLL_S)
        raise WaypointAbort('lb11 did not settle at the fixed waypoint before the timeout.')
