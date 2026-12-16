"""Verify the placement policy with repeatable inspections, adversarial delivery orders and pallet exchange."""

import argparse
import json
import random
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from itertools import repeat

from build_cell import BUFFER_LAYOUTS
from pallet_order import HANDOFF, Staging, arrivals, buffer_sites, verify


def check_case(case, layout="standard8"):
    mission, labels, seed = case
    items = arrivals(mission, seed, labels)
    rng = random.Random(991)
    sequences = [
        items,
        items[::-1],
        sorted(items, key=lambda p: ("FNH".index(p.label), p.kind, p.id)),
        sorted(items, key=lambda p: ("HNF".index(p.label), p.kind, p.id)),
    ]
    for _ in range(7):
        perm = items.copy()
        rng.shuffle(perm)
        sequences.append(perm)
    prefix_peak = peak = exchange_peak = 0
    for k, sequence in enumerate(sequences):
        stage = Staging(mission, layout)
        prefix = [move for item in sequence for move in stage.accept(item)]
        if [move.item for move in prefix if move.source == HANDOFF] != [p.id for p in sequence]:
            raise ValueError("arrival order mismatch")
        if k == 0:
            canonical = stage.places.copy()
            status, suffix = stage.finish()
            alternate = stage.exchange()
        elif stage.places != canonical:
            raise ValueError("sorted inspection sites depend on arrival order")
        stage_peak, staged = verify(items, prefix, False, buffers=stage.buffers)
        if staged != canonical:
            raise ValueError("inspection ledger and transfer replay disagree")
        used, sites = verify(items, prefix + suffix, status == "complete", buffers=stage.buffers)
        if k == 0:
            expected = sites.copy()
            transfers = len(prefix) + len(suffix)
        elif sites != expected:
            raise ValueError("terminal locations depend on the arrival order")
        # Also verify the constructive two-pallet layout independently, including when a single one fits.
        peak2, two = verify(items, prefix + alternate, True, allow_exchange=True, buffers=stage.buffers)
        if len(two) != len(items) or any(p.surface not in ("pallet", "dispatched") for p in two.values()):
            raise ValueError("incomplete two-pallet check")
        if len(alternate[0].outgoing) != sum(p.surface == "dispatched" for p in two.values()):
            raise ValueError("dispatched inventory mismatch")
        prefix_peak = max(prefix_peak, stage_peak)
        peak = max(peak, used)
        exchange_peak = max(exchange_peak, peak2)
    return {
        "mission": mission,
        "labels": labels,
        "seed": seed,
        "status": status,
        "count": len(items),
        "on_pallet": sum(p.surface == "pallet" for p in sites.values()),
        "transfer_count_first_order": transfers,
        "orders": len(sequences),
        "peak_buffer": peak,
        "stage_peak": prefix_peak,
        "two_pallet_peak": exchange_peak,
        "two_pallet_counts": [len(alternate[0].outgoing), len(items) - len(alternate[0].outgoing)],
    }


def summarize(rows):
    summary = {}
    for mission in ("base", "challenge"):
        random_cases = [row for row in rows if row["mission"] == mission and row["labels"] == "random"]
        passing = [r for r in random_cases if r["status"] == "complete"]
        summary[mission] = {
            "random_cases": len(random_cases),
            "single_pallet_complete": len(passing),
            "single_pallet_unresolved_seeds": [
                r["seed"] for r in random_cases if r["status"] != "complete"
            ],
            "random_arrival_replays": sum(r["orders"] for r in random_cases),
            "two_pallet_complete": len(random_cases),
            "peak_buffer_on_single_pallet": max((r["peak_buffer"] for r in passing), default=0),
            "stage_peak": max(r["stage_peak"] for r in random_cases),
        }
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seeds", type=int, default=256)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--buffer-layout", choices=BUFFER_LAYOUTS, default="standard8")
    args = parser.parse_args()
    if args.seeds < 1 or args.workers < 1:
        parser.error("seeds and workers must be positive")
    cases = [(m, l, 7) for m in ("base", "challenge") for l in ("practice", "heavy", "fragile")]
    cases.extend((m, "random", s) for s in range(args.seeds) for m in ("base", "challenge"))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(check_case, cases, repeat(args.buffer_layout)))
    result = {
        "units": "mm",
        "model": "placement_geometry",
        "random_seed_range": [0, args.seeds - 1],
        "orders_per_case": 11,
        "deck": [300, 200, 150],
        "buffer_layout": args.buffer_layout,
        "buffer_capacity": len(buffer_sites(args.buffer_layout)),
        "min_gap": 2,
        "min_support_fraction": 0.75,
        "summary": summarize(rows),
        "cases": rows,
    }
    print(json.dumps(result["summary"], indent=2))
    if args.output:
        args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
