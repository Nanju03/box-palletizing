"""Inspection PC event rules. No ROS, serial writes or motion side effects."""

import json

from bench_tracker import BenchTracker
from object_data import Label, ObjectData, PLATES


def unique_fields(pairs):
    data = dict(pairs)
    if len(data) != len(pairs):
        raise ValueError("Duplicate JSON field")
    return data


class InspectionFlow:
    def __init__(self):
        self.tracker = BenchTracker()
        self.loaded = False
        self.scanned = False

    def invalidate(self):
        # Retain occupancy across a lost connection, but discard spatial evidence.
        self.tracker.lose_position()
        self.loaded = self.scanned = False

    def before_motion(self, wire):
        verb = wire.split(',')[0]
        if verb == 'INDEX':
            scan = self.tracker.snapshot()['plate_at_inspection']
            if not self.loaded or self.tracker.incoming is not None:
                raise ValueError('Entry placement, release and NERO clearance not confirmed')
            if scan in self.tracker.plates and not self.scanned:
                raise ValueError('Inspection label and tray stop not confirmed')
        self.tracker.before_send(wire)  # Also blocks INDEX if exit still occupied.
        if verb != 'SPIN':
            self.loaded = False
        self.scanned = False

    def accept(self, channel, payload, session):
        """Called only while a stable ROBOT stop has been verified by the bridge."""
        item = json.loads(payload, object_pairs_hook=unique_fields)
        if not isinstance(item, dict):
            raise ValueError("Expected an object")
        tracker = self.tracker
        snap = tracker.snapshot()
        if not tracker.stopped:
            raise ValueError("No confirmed stop")
        if channel == 'nero':
            obj = ObjectData.from_dict(item)
            if obj.location in ('TABLE', 'NERO') and snap['plate_at_entry'] in tracker.plates:
                raise ValueError("Entry occupied, wait for the next verified stop")
            duplicate = tracker.plates.get(obj.location) == obj
            tracker.receive_nero(obj)
            if duplicate:
                return 'DUPLICATE', obj.id
            return ('NERO_PLACED' if obj.location in PLATES else 'NERO_OBJECT'), obj.id

        if item.get('session') != session or item.get('source') != channel:
            raise ValueError("Wrong source or board session")
        after = item.get('after')
        if channel == 'vision':
            obj = ObjectData.from_dict(item.get('object'))
            tracker.observe(obj, after)
            if obj.location == snap['plate_at_entry']:
                self.loaded = (obj.pose is not None and item.get('released') is True
                               and item.get('nero_clear') is True)
                return ('LOAD_ACCEPTED' if self.loaded else 'LOAD_PENDING'), obj.id
            if obj.location == snap['plate_at_inspection']:
                self.scanned = (obj.label != Label.UNKNOWN and obj.type != 'UNKNOWN'
                                and item.get('tray_stopped') is True)
                return ('LABEL_CONFIRMED' if self.scanned else 'LABEL_PENDING'), obj.id
            return ('EXIT_OBSERVED' if tracker.snapshot()['can_plan']
                    else 'EXIT_PENDING'), obj.id

        if channel == 'panda':
            if not all(item.get(key) is True for key in ('picked', 'arm_clear', 'empty')):
                raise ValueError("Pick, arm clearance and empty plate must all be confirmed")
            picked = tracker.confirm_pick(item.get('id'), after)
            return 'PLATE_EMPTY', picked.id
        raise ValueError("Unknown channel")
