from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from Interaction import guarded_waypoint as waypoint


class Flight:
    def __init__(self, monkeypatch):
        self.now = 10.0
        self.own = (0.0, 0.0, 1.0)
        self.peer = (2.4, 0.0, 1.0)
        self.guard = waypoint.GuardedWaypoint((0.2, 0.0, 1.0), (1.0, 0.0, 1.0), self.peer, self.peer)
        monkeypatch.setattr(waypoint, 'time', SimpleNamespace(
            monotonic=lambda: self.now, time=lambda: 1000.0 + self.now,
        ))
        self.refresh()

    def update(self, subject, position, age=0):
        self.guard.observe(subject, {
            'tvec': position,
            'mocap_timing': {'wait_return_monotonic_s': self.now - age},
        })

    def refresh(self):
        self.update('lb11', self.own)
        self.update('lb12', self.peer)

    def sleep(self, duration):
        self.now += duration
        self.refresh()

    def prepare(self):
        self.guard.prepare(self.own, 1.0, self.sleep, 0.5)


def test_fixed_segment_is_checked_even_when_both_endpoints_clear(monkeypatch):
    flight = Flight(monkeypatch)
    flight.peer = (1.5, 0.0, 1.0)
    flight.guard = waypoint.GuardedWaypoint((2.8, 0.0, 1.0), (3.1, 0.0, 1.0), flight.peer, flight.peer)
    flight.refresh()

    with pytest.raises(waypoint.WaypointAbort, match='Fixed route passes'):
        flight.prepare()


@pytest.mark.parametrize('position', [(2.15, 0.0, 1.0), (2.4, 0.0, float('nan'))])
def test_departed_or_invalid_peer_blocks_movement(monkeypatch, position):
    flight = Flight(monkeypatch)
    flight.prepare()
    flight.update('lb12', position)
    goto = Mock()

    with pytest.raises(waypoint.WaypointAbort):
        flight.guard._move(flight.guard.takeoff, flight.guard.start, 0, goto,
                           flight.sleep, 0.0, Mock())

    goto.assert_not_called()


def test_motion_stops_issuing_commands_if_vicon_goes_stale(monkeypatch):
    flight = Flight(monkeypatch)
    flight.prepare()
    goto = Mock()

    def peer_occluded(duration):
        flight.now += duration
        flight.update('lb11', flight.own)

    with pytest.raises(waypoint.WaypointAbort, match='Fresh, synchronized'):
        flight.guard._move(flight.guard.takeoff, flight.guard.start, 0, goto,
                           peer_occluded, 0.0, Mock())

    goto.assert_called_once()


def test_corridor_guard_catches_drift_during_hover(monkeypatch):
    flight = Flight(monkeypatch)
    flight.prepare()
    flight.update('lb11', (1.0, 0.15, 1.0))

    with pytest.raises(waypoint.WaypointAbort, match='flight corridor'):
        flight.guard.monitored_sleep(Mock(), 0.025)


def test_lb11_stages_after_lb12_reaches_its_target(monkeypatch):
    flight = Flight(monkeypatch)
    peer_target = (3.0, 0.0, 1.0)
    flight.guard = waypoint.GuardedWaypoint(
        (0.2, 0.0, 1.0), (1.0, 0.0, 1.0), flight.peer, peer_target,
    )
    flight.refresh()
    flight.prepare()
    commands = []

    class Ready(Exception):
        pass

    def sleep(duration):
        flight.peer = (min(peer_target[0], flight.peer[0] + duration * 0.5), 0.0, 1.0)
        flight.sleep(duration)

    def go_to(x, y, z, *_args, **_kwargs):
        assert flight.peer[0] >= peer_target[0] - waypoint.PEER_PARK_RADIUS_M
        flight.own = (x, y, z)
        commands.append(flight.own)

    def send_status(message):
        assert message['action'] == 'go'
        assert commands == [flight.guard.start]
        raise Ready

    with pytest.raises(Ready):
        flight.guard.run(go_to, sleep, 0.0, Mock(), send_status)


def test_accepted_requests_repeat_only_after_return_and_use_fixed_target(monkeypatch):
    flight = Flight(monkeypatch)
    flight.prepare()
    commands = []
    arrivals = []
    readiness = []

    def go_to(x, y, z, yaw, duration, *, relative):
        commands.append(((x, y, z), yaw, duration, relative))
        flight.own = (x, y, z)

    class EndTest(Exception):
        pass

    def request_move(message):
        assert commands[0][0] == flight.guard.start
        readiness.append(message['action'])
        if len(readiness) == 4:
            raise EndTest
        flight.guard.request(message['action'], message['sequence'] - 1)
        assert not flight.guard._move_requested
        flight.guard.request(message['action'], message['sequence'])

    def sleep(duration):
        flight.guard.request('go', 1)  # A repeated message during flight is discarded.
        flight.sleep(duration)

    def record(group, event, *, name):
        if name == 'Guarded Waypoint Reached':
            arrivals.append(event)

    flight.peer = (2.4, 0.10, 1.0)  # A live offset within lb12's parked area.
    flight.refresh()
    with pytest.raises(EndTest):
        flight.guard.run(go_to, sleep, 0.0, record, request_move)

    assert [command[0] for command in commands] == [
        flight.guard.start, flight.guard.waypoint, flight.guard.start, flight.guard.waypoint,
    ]
    assert [arrival['trial'] for arrival in arrivals] == [0, 1, 1, 2]
    assert readiness == ['go', 'return', 'go', 'return']
    assert [command[2] for command in commands] == pytest.approx([0.875, 3.5, 3.5, 3.5])
    assert not any(command[3] for command in commands)
    assert all(arrival['minimum_separation_xy_m'] > 0.8 for arrival in arrivals)
