"""Inspection PC startup rehearsal. Test packets only, with no device or network I/O.

Use one instance per run. Feed the two APP_READY reports, call start() on an
explicit START and process incoming reports with receive(). Each returned pair
is one fan-out: enqueue BOTH packets without waiting for the first reply.
Call tick() while waiting. A rejected report or timeout latches HOLD. Reconcile
physical state before beginning a new rehearsal with a new run ID.
"""
from copy import deepcopy
from functools import wraps
import json
import math
import re
import time

ROBOTS = ("nero", "panda")
INSPECTION = "inspection"

# Inspection inputs: bottom_camera = L515, top_camera and side_camera = separate D435i units.
# Local device/application status only. Inventory is not part of startup readiness.
# Robot clearance, path/empty-hand evidence and table motion state have separate checks.
READY_SIGNALS = {
    "nero": ("controller", "gripper", "d435", "object_detector"),
    INSPECTION: ("board", "bottom_camera", "top_camera", "side_camera", "label_model"),
    "panda": ("controller", "gripper", "stacking_algorithm"),
}


def missing_devices(role, status):
    """Local diagnostics used to compute ready. Only explicit success counts."""
    return [name for name in READY_SIGNALS[role] if status.get(name) is not True]



def _check(condition, reason):
    if not condition:
        raise ValueError(reason)


def _identifier(value):
    _check(isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", value),
           "invalid identifier")
    return value


def _encode(packet):
    return json.dumps(packet, sort_keys=True, allow_nan=False, separators=(",", ":"))


def _guard(action):
    @wraps(action)
    def guarded(self, *args, **kwargs):
        self.tick()
        try:
            return action(self, *args, **kwargs)
        except (KeyError, TypeError, ValueError) as error:
            self.invalidate_preset(str(error))
            raise ValueError(self.hold) from error
    return guarded


class DualHome:
    """Single-threaded, test-only state machine. The timeout is a simulation parameter."""

    def __init__(self, *, batch, sessions, timeout_s=30, clock=time.monotonic):
        _check(set(sessions) == {INSPECTION, *ROBOTS}, "three sender sessions required")
        _check(type(timeout_s) in (int, float) and math.isfinite(timeout_s) and timeout_s > 0,
               "invalid timeout")
        self.batch = _identifier(batch)
        self.sessions = {k: _identifier(v) for k, v in sessions.items()}
        self.clock, self.timeout_s = clock, timeout_s
        self.phase, self.hold, self.deadline = "WAIT_APPS", None, None
        self.run_id = self.session = self.request_id = None
        self._context = None
        self._seen, self._arrived = {}, set()

    def invalidate_preset(self, reason="plate 2 preset lost"):
        """Call on manual movement, loss of reference or board reset. No auto-resume."""
        self._context = None
        self.hold = self.hold or reason
        self.phase = "HOLD"

    def tick(self):
        """Check for missing reports even when there is no new input."""
        if self.deadline is not None and self.clock() >= self.deadline:
            self.invalidate_preset(f"timeout in {self.phase}")
        if self._context is not None and self._context != (self.run_id, self.session):
            self.invalidate_preset()
        if self.phase == "HOLD":
            raise ValueError(self.hold)

    def _packet(self, source, target, event, event_id, data):
        waiting = event == "APP_READY"
        return dict(v=2, mode="test", batch=self.batch, run_id=None if waiting else self.run_id,
                    source=source, target=target, sender_session=self.sessions[source],
                    session=None if waiting else self.session, event=event, event_id=event_id,
                    index_seq=0 if event == "HOME_DONE" else None, plate=None, object_id=None,
                    data=data)

    def _fanout(self, event, **data):
        # Each inspection event occurs once per run, with one shared ID for both recipients.
        return [self._packet(INSPECTION, target, event, "start-" + event, deepcopy(data))
                for target in ROBOTS]

    @_guard
    def start(self, run_id, session, *, stopped, robot_mode, parallel_paths_checked):
        """Start after manual setup. The team sets plate 2 as the next detection before launch."""
        if self.run_id is not None and (run_id, session) == (self.run_id, self.session):
            return []  # repeated button press must not reissue a motion
        _check(self.phase == "READY", "both APP_READY reports required")
        _check(stopped is True and robot_mode is True and parallel_paths_checked is True,
               "inspection or parallel approach not verified")
        self.run_id, self.session = _identifier(run_id), _identifier(session)
        self._context = (self.run_id, self.session)
        self.phase, self.deadline = "PREPARING", self.clock() + self.timeout_s
        return self._fanout("PREPARE", target_count=22)

    @_guard
    def receive(self, packet):
        """Validate one startup report. Duplicates never count as the other robot."""
        source = packet["source"]
        event_id = _identifier(packet["event_id"])
        _check(source in ROBOTS, "unknown robot")
        key, raw = (source, event_id), _encode(packet)
        if key in self._seen:
            _check(raw == self._seen[key], "conflicting duplicate")
            return []

        if self.phase == "WAIT_APPS":
            event, data = "APP_READY", dict(ready=True, arm_clear=True)
        elif self.phase == "PREPARING":
            event = "PREPARED"
            data = dict(ready=True, arm_clear=True, empty_hand=True, path_checked=True)
        elif self.phase == "HOMING":
            event = source.upper() + "_HOME_DONE"
            data = dict(home_id="h01", at_home=True, arm_clear=True, stopped=True, empty_hand=True)
        else:
            raise ValueError(f"unexpected report in {self.phase}")
        expected = self._packet(source, INSPECTION, event, event_id, data)
        _check(raw == _encode(expected), f"invalid {source} {event} report or context")
        self._seen[key] = raw
        if self.deadline is None:
            self.deadline = self.clock() + self.timeout_s
        self._arrived.add(source)
        if len(self._arrived) < 2:
            return []
        self._arrived.clear()
        if self.phase == "WAIT_APPS":
            self.phase = "READY"
        elif self.phase == "PREPARING":
            self.phase, self.deadline = "HOMING", self.clock() + self.timeout_s
            return self._fanout("ROBOT_HOME_REQUEST", home_id="h01")
        else:
            # Do not extend the deadline when only the last arm has just reported.
            self.phase = "ROBOTS_HOME"
        return []

    @_guard
    def request_table_home(self, *, session, next_id, nero_clear, panda_clear, stopped):
        """Record a single local HOME intent after rechecking both current clearances."""
        _check(self.phase == "ROBOTS_HOME" and session == self.session,
               "both home reports and current board session required")
        _check(type(next_id) is int and 0 < next_id < 2**32, "invalid board request ID")
        _check(nero_clear is True and panda_clear is True and stopped is True,
               "fresh clearances and stopped table required")
        self.phase, self.deadline = "TABLE_HOMING", self.clock() + self.timeout_s
        self.request_id = next_id
        return dict(mode="test", event="HOME", run_id=self.run_id, session=session,
                    request_id=next_id, arm_clear=True)

    @_guard
    def confirm_table_home(self, *, session, request_id, ack, done, fresh, ready, detected,
                           no_fault, repeat, station, index_seq, where, stopped, physical_plate=None):
        """Check controller feedback. WHERE is a logical position.

        No plate reader is required. If an independent observation contradicts
        the setup, reject it even when the controller reports AT,2.
        """
        _check(self.phase == "TABLE_HOMING" and session == self.session
               and type(request_id) is int and request_id == self.request_id,
               "unexpected table HOME completion")
        _check(all(x is True for x in (ack, done, fresh, ready, detected, no_fault, stopped))
               and repeat is False,
               "table HOME not verified")
        values = station, index_seq, where
        _check(all(type(x) is int for x in values) and values == (0, 0, 2),
               "station, index or WHERE mismatch")
        _check(physical_plate is None or (type(physical_plate) is int and physical_plate == 2),
               "physical plate contradicts preset")
        self.phase, self.deadline = "HOME_DONE", None
        return self._fanout("HOME_DONE", station=0, plates=[1, 2, 3], stopped=True,
                            request_id=request_id)
