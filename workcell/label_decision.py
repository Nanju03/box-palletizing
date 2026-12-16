"""Offline label confirmation and routing for the palletizing cell."""

import argparse
import json
import sys
from collections.abc import Mapping
from dataclasses import dataclass


LABELS = frozenset({"N", "H", "F"})


@dataclass(frozen=True)
class LabelDecision:
    label: str | None
    status: str
    reason: str


def _valid_score(value):
    return type(value) in (int, float) and 0 <= value <= 1


def _rank_scores(scores):
    if not isinstance(scores, Mapping) or set(scores) != LABELS:
        raise ValueError("Each usable frame must provide scores for N, H and F.")
    if not all(_valid_score(score) for score in scores.values()):
        raise ValueError("Each score must be a number between 0 and 1.")
    ranked = sorted(scores.items(), key=lambda entry: entry[1], reverse=True)
    first, second, _ = ranked
    label, score = first
    return label, score, score - second[1]


def confirm_label(frames, *, min_score, min_margin, final_attempt=False):
    """Confirm two frames of one stationary parcel. None is a rejected view."""
    if not _valid_score(min_score) or not _valid_score(min_margin) or min_margin == 0:
        raise ValueError("Require 0 <= min_score <= 1 and 0 < min_margin <= 1.")
    if len(frames) != 2:
        raise ValueError("Provide two views from the same inspection stop.")

    ranked = [_rank_scores(frame) if frame is not None else None for frame in frames]
    status = "hold" if final_attempt else "retry"
    if any(view is None for view in ranked):
        return LabelDecision(None, status, "unusable_view")
    first, second = ranked
    if any(score < min_score or margin < min_margin for _, score, margin in ranked):
        return LabelDecision(None, status, "weak_or_ambiguous")
    if first[0] != second[0]:
        return LabelDecision(None, status, "disagreement")
    return LabelDecision(first[0], "confirmed", "consistent")


def route_parcel(label, *, floor_possible, stack_possible, buffer_possible, final_fragile_phase):
    """Choose an action using feasible targets already checked by the planner."""
    if label is None:
        return "hold_unclassified"
    if label not in LABELS:
        raise ValueError("Expected a confirmed N, H or F label.")
    if label == "H":
        return "place_floor" if floor_possible else "wait_for_target"
    if label == "F" and buffer_possible and not final_fragile_phase:
        return "buffer"
    if stack_possible:
        return "place_stack"
    if floor_possible:
        return "place_floor"
    return "wait_for_target"


def main():
    parser = argparse.ArgumentParser(description="Confirm two offline N/H/F score maps from JSON stdin.")
    parser.add_argument("--min-score", type=float, required=True)
    parser.add_argument("--min-margin", type=float, required=True)
    parser.add_argument("--final-attempt", action="store_true")
    args = parser.parse_args()
    try:
        frames = json.load(sys.stdin)
        if not isinstance(frames, list):
            raise ValueError("Expected a JSON array of two frames.")
        decision = confirm_label(
            frames, min_score=args.min_score, min_margin=args.min_margin,
            final_attempt=args.final_attempt,
        )
    except ValueError as error:
        parser.error(str(error))
    print(json.dumps(vars(decision)))


if __name__ == "__main__":
    main()
