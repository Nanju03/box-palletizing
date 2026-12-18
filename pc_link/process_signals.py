"""Read-only contract for a three-plate trial. No hardware calls or motion permissions."""
from dataclasses import dataclass
from parcel_store import ID, check, encode

INSPECTION, NERO, PANDA = "inspection", "nero", "panda"
ROLES = (INSPECTION, NERO, PANDA)


@dataclass(frozen=True)
class Step:
    source: str
    event: str
    plate: int | None = None
    object_id: str | None = None


class Trial:
    """Rehearse external NERO preparation alongside handoff and inspection.

    The synthetic fixture already knows the supply order. PREPARE_NEXT reserves
    only a stop and plate. INPUT_READY binds the actual pick to that slot once
    both branches have finished. A restart requires a fresh run ID.
    """

    def __init__(self, objects, *, run, batch, board, sessions, plates, station=0, index=0):
        for value in (run, batch, board, *sessions.values(), *objects):
            check(isinstance(value, str) and ID.fullmatch(value), "invalid identifier")
        check(set(sessions) == set(ROLES), "all three PC sessions required")
        check(objects and len(objects) == len(set(objects)), "expected unique object IDs")
        check(sorted(plates) == [1, 2, 3] and all(type(p) is int for p in plates), "plate map")
        check(type(station) is int and station in range(3) and type(index) is int
              and 0 <= index < 2**32 - len(objects) - 1, "initial board status")
        self.run, self.batch, self.board = run, batch, board
        self.sessions, self.objects = dict(sessions), tuple(objects)
        self.plates = tuple(plates)  # physical numbers at input, inspection and handoff
        self.index, self.station = index, station
        self.occupied = {p: None for p in plates}
        self.labels, self.finished, self.seen = {}, {}, {}
        self.hold = None
        self.preparation = None
        self.feed_count = 0
        self.feed_closed = False
        self._steps = self._schedule()
        self.step = next(self._steps)

    @property
    def slot_key(self):
        return f"s{self.index}-p{self.plates[0]}"

    def _schedule(self):
        yield Step(INSPECTION, "CELL_READY")
        for stop in range(len(self.objects) + 2):
            feed, scan, handoff = self.plates
            if not self.feed_closed:
                obj = self.objects[stop]
                check(self.occupied[feed] is None, "cannot reuse occupied plate")
                yield Step(INSPECTION, "PREPARE_NEXT", feed)
                self.preparation = Step(NERO, "NERO_PICKED", feed, obj)

            outgoing = self.occupied[handoff]
            if outgoing:
                yield Step(INSPECTION, "HANDOFF_READY", handoff, outgoing)
                yield Step(PANDA, "PANDA_PICKED", handoff, outgoing)
                yield Step(PANDA, "PANDA_CLEAR", handoff, outgoing)
                yield Step(INSPECTION, "PLATE_EMPTY", handoff, outgoing)
                self.occupied[handoff] = None
                yield Step(PANDA, "PANDA_PLACED", handoff, outgoing)
            else:
                yield Step(PANDA, "PANDA_CLEAR")

            current = self.occupied[scan]
            if current:
                yield Step(INSPECTION, "SPIN_START", scan, current)
                yield Step(INSPECTION, "SPIN_VERIFIED", scan, current)
                yield Step(INSPECTION, "LABEL_CONFIRMED", scan, current)
                yield Step(PANDA, "RESULT_STORED", scan, current)

            if not self.feed_closed:
                # A pick may have arrived at any point since PREPARE_NEXT.
                if self.preparation:
                    yield self.preparation
                yield Step(INSPECTION, "INPUT_READY", feed, obj)
                yield Step(NERO, "FACE_READY", feed, obj)
                yield Step(INSPECTION, "FACE_CAPTURED", feed, obj)
                yield Step(NERO, "NERO_PLACED", feed, obj)
                yield Step(NERO, "NERO_CLEAR", feed, obj)
                yield Step(INSPECTION, "LOAD_ACCEPTED", feed, obj)
                self.occupied[feed] = obj
                self.feed_count += 1
                if self.feed_count == len(self.objects):
                    yield Step(NERO, "FEED_COMPLETE")
                    yield Step(INSPECTION, "FEED_CLOSED")
                    self.feed_closed = True

            if any(self.occupied.values()):
                yield Step(INSPECTION, "INDEX_REQUEST")
                yield Step(INSPECTION, "INDEX_ACK")
                yield Step(INSPECTION, "INDEX_DONE")
                self.plates = handoff, feed, scan
                self.station = (self.station + 1) % 3
                self.index += 1
        check(not any(self.occupied.values()) and set(self.finished) == set(self.objects),
              "batch has unfinished transfers")
        yield Step(INSPECTION, "TABLE_DRAINED")

    def expected(self, *, preparation=False):
        """Return the main event, or the concurrent pick if one is outstanding."""
        s = self.preparation if preparation else self.step
        if self.hold or not s:
            return None
        req = ("index" if s.event.startswith("INDEX_") else
               "cell" if s.object_id is None else "item/" + s.object_id)
        return dict(run_id=self.run, batch=self.batch, board_session=self.board,
                    sender_session=self.sessions[s.source], source=s.source,
                    request_id=f"{self.index}/{req}", index_seq=self.index,
                    plate=s.plate, object_id=s.object_id, event=s.event)

    def _verify(self, step, evidence):
        event, obj = step.event, step.object_id
        remaining = len(self.objects) - self.feed_count
        required = {
            "CELL_READY": {"stopped": True, "plates": list(self.plates),
                           "station": self.station},
            "PREPARE_NEXT": {"stopped": True, "slot_key": self.slot_key,
                             "remaining": remaining, "entry_allowed": False},
            "NERO_PICKED": {"slot_key": self.slot_key, "picked": True,
                            "path_checked": True, "arm_clear": True},
            "HANDOFF_READY": {"stopped": True, "occupied": True, "fresh_pose": True},
            "PANDA_PICKED": {"picked": True},
            "PANDA_CLEAR": {"arm_clear": True},
            "PLATE_EMPTY": {"empty": True},
            "SPIN_START": {"target_deg": 360, "cameras_ready": True,
                           "nero_clear": True, "panda_clear": True},
            "SPIN_VERIFIED": {"turn_verified": True, "tray_stopped": True, "capture_complete": True},
            "INPUT_READY": {"empty": True, "stopped": True, "tray_stopped": True,
                            "remaining": remaining, "slot_key": self.slot_key, "entry_allowed": True},
            "FACE_READY": {"slot_key": self.slot_key, "presented": True},
            "FACE_CAPTURED": {"fresh": True, "usable": True},
            "NERO_PLACED": {"slot_key": self.slot_key, "released": True},
            "NERO_CLEAR": {"arm_clear": True, "parked": obj == self.objects[-1]},
            "LOAD_ACCEPTED": {"slot_key": self.slot_key, "occupied": True, "count": self.feed_count + 1},
            "FEED_COMPLETE": {"count": len(self.objects), "last_object_id": self.objects[-1], "parked": True},
            "FEED_CLOSED": {"count": len(self.objects), "last_object_id": self.objects[-1], "closed": True},
            "INDEX_REQUEST": {"nero_clear": True, "panda_clear": True, "trays_stopped": True},
            "INDEX_ACK": {"accepted": True},
            "INDEX_DONE": {"done": True, "state": "READY", "detected": True, "fault": "-",
                           "repeat": False, "station": (self.station + 1) % 3,
                           "new_index_seq": self.index + 1},
            "TABLE_DRAINED": {"count": len(self.objects), "all_empty": True},
        }
        if event == "LABEL_CONFIRMED":
            label = evidence.get("label")
            check(label in ("N", "H", "F") and evidence.get("tray_stopped") is True,
                  "classification missing or small tray still moving")
            self.labels[obj] = label
        elif event == "RESULT_STORED":
            check(evidence.get("label") == self.labels[obj] and
                  evidence.get("status") in ("stored", "duplicate"), "Panda label not confirmed")
        elif event == "PANDA_PLACED":
            dest = evidence.get("destination")
            check(dest in ("PALLET", "BUFFER") and evidence.get("verified") is True,
                  "destination not confirmed")
            self.finished[obj] = dest
        elif event == "HANDOFF_READY":
            check(obj in self.labels and encode(evidence) == encode(required[event]),
                  "no confirmed label or fresh handoff pose")
        else:
            check(encode(evidence) == encode(required[event]), f"invalid {event} evidence")

    def accept(self, message):
        """Exact retransmissions are idempotent. A rejected event never advances a step."""
        try:
            check(isinstance(message, dict), "expected an event object")
            key = tuple(message[k] for k in ("run_id", "request_id", "source", "event"))
            raw = encode(message)
            if key in self.seen:
                check(raw == self.seen[key], "conflicting duplicate")
                return "duplicate"
            check(not self.hold and self.step is not None, "trial is stopped")
            packet = dict(message)
            evidence = packet.pop("evidence")
            picking = packet["event"] == "NERO_PICKED"
            check(encode(packet) == encode(self.expected(preparation=picking)),
                  "unexpected event, ID, session or stop")
            check(isinstance(evidence, dict), "missing evidence")
            step = self.preparation if picking else self.step
            self._verify(step, evidence)
            self.seen[key] = raw
            if picking:
                self.preparation = None
            if step is self.step:
                self.step = next(self._steps, None)
            return "accepted"
        except (KeyError, TypeError, ValueError) as exc:
            self.hold = self.hold or str(exc)
            return "hold"

    def summary(self):
        return dict(index_seq=self.index, station=self.station, plates=list(self.plates),
                    slots=[self.occupied[p] for p in self.plates],
                    preparation=self.expected(preparation=True), feed_closed=self.feed_closed,
                    table_drained=self.step is None and not self.hold,
                    pallet_count=sum(d=="PALLET" for d in self.finished.values()),
                    buffer_count=sum(d=="BUFFER" for d in self.finished.values()),
                    finished=dict(self.finished), hold=self.hold, next=self.expected())


def release_supply_lock(trial, batch, zone, confirmed_ns, feed_result, accepted_event):
    """Release the matching grid lock only after verified trial acceptance.

    Call with the local FeedParcel result and the coordinator's validated
    LOAD_ACCEPTED record. Never use the network storage receipt here.
    """
    if trial.hold or not isinstance(accepted_event, dict):
        return False
    slot = feed_result.slot
    key = (trial.run, f"{slot.index_seq}/item/{feed_result.object_id}", INSPECTION, "LOAD_ACCEPTED")
    if not (trial.seen.get(key) == encode(accepted_event) and
            accepted_event.get("event") == "LOAD_ACCEPTED" and
            accepted_event.get("source") == INSPECTION and
            accepted_event.get("evidence", {}).get("occupied") is True and
            accepted_event.get("object_id") == feed_result.object_id and
            accepted_event.get("plate") == slot.slot_id and
            accepted_event.get("index_seq") == slot.index_seq and
            accepted_event.get("board_session") == slot.board_boot_id):
        return False
    return batch.transfer_complete(zone, confirmed_ns, feed_result)
