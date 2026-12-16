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
    """A conservative serial rehearsal, in Panda -> inspection -> NERO stop order.

    The event log is a record of observations. Each accepted observation advances
    the rehearsal once. A process restart requires a new inventory and run ID.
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
        self._steps = self._schedule()
        self.step = next(self._steps)

    def _schedule(self):
        yield Step(INSPECTION, "CELL_READY")
        for stop in range(len(self.objects) + 2):
            feed, scan, handoff = self.plates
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
                yield Step(INSPECTION, "LABEL_CONFIRMED", scan, current)
                yield Step(PANDA, "RESULT_STORED", scan, current)

            if stop < len(self.objects):
                obj = self.objects[stop]
                check(self.occupied[feed] is None, "cannot reuse occupied plate")
                yield Step(INSPECTION, "INPUT_READY", feed, obj)
                yield Step(NERO, "FACE_READY", feed, obj)
                yield Step(INSPECTION, "FACE_CAPTURED", feed, obj)
                yield Step(NERO, "NERO_PLACED", feed, obj)
                yield Step(NERO, "NERO_CLEAR", feed, obj)
                yield Step(INSPECTION, "LOAD_ACCEPTED", feed, obj)
                self.occupied[feed] = obj
                if stop == len(self.objects) - 1:
                    yield Step(NERO, "FEED_COMPLETE")
            else:
                yield Step(NERO, "NERO_CLEAR")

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

    def expected(self):
        if self.hold or not self.step:
            return None
        s = self.step
        req = ("index" if s.event.startswith("INDEX_") else
               "cell" if s.object_id is None else "item/" + s.object_id)
        return dict(run_id=self.run, batch=self.batch, board_session=self.board,
                    sender_session=self.sessions[s.source], source=s.source,
                    request_id=f"{self.index}/{req}", index_seq=self.index,
                    plate=s.plate, object_id=s.object_id, event=s.event)

    def _verify(self, evidence):
        event, obj = self.step.event, self.step.object_id
        required = {
            "CELL_READY": {"stopped": True, "empty": True, "plates": list(self.plates),
                           "station": self.station},
            "HANDOFF_READY": {"stopped": True, "occupied": True, "fresh_pose": True},
            "PANDA_PICKED": {"picked": True},
            "PANDA_CLEAR": {"arm_clear": True},
            "PLATE_EMPTY": {"empty": True},
            "INPUT_READY": {"empty": True, "stopped": True},
            "FACE_READY": {"presented": True},
            "FACE_CAPTURED": {"fresh": True, "usable": True},
            "NERO_PLACED": {"released": True},
            "NERO_CLEAR": {"arm_clear": True},
            "LOAD_ACCEPTED": {"occupied": True},
            "FEED_COMPLETE": {"count": len(self.objects)},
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
            check(encode(packet) == encode(self.expected()), "unexpected event, ID, session or stop")
            check(isinstance(evidence, dict), "missing evidence")
            self._verify(evidence)
            self.seen[key] = raw
            self.step = next(self._steps, None)
            return "accepted"
        except (KeyError, TypeError, ValueError) as exc:
            self.hold = self.hold or str(exc)
            return "hold"

    def summary(self):
        return dict(index_seq=self.index, station=self.station, plates=list(self.plates),
                    slots=[self.occupied[p] for p in self.plates],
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
