"""Отделить число созданных строк контакта от числа строк, приложивших импульс."""
import argparse
import csv
import sys
from statistics import mean

from editor_tails import SCENES, Source, floor, interval, timing, top


def checked_audit(source, scene, count):
    rounds = []
    for n in range(1, count + 1):
        for mode in ("audit", "box"):
            stem = f"baseline-audit/{n}-{scene}-{mode}"
            r, s, m, load = source.lines(stem + ".ok")[0].split()
            if (int(r), s, m) != (n, scene, mode) or any(not 0 <= int(x) <= 25 for x in load.split("/")):
                raise ValueError(stem)
            frames = source.csv(stem + (".audit" if mode == "audit" else ".box"))
            if mode == "audit":
                rounds.append(frames)
    return rounds


def summarize(source, timing_rounds, count, writer):
    times, _ = timing(source, "baseline", ["base", "box"], timing_rounds)
    writer.writerow(("scene", "selector", "frames", "field", "mean", "lower95", "upper95", "max_range_same_frame"))
    for scene in SCENES:
        rounds = checked_audit(source, scene, count)
        for selector in ("base", "box"):
            selected = top(floor(times[scene, selector]))
            for ids in (selected, selected[:1], range(600)):
                label = "all" if len(ids) == 600 else " ".join(map(str, ids))
                for key in rounds[0][0]:
                    if key == "frame":
                        continue
                    span = max(max(v) - min(v) for v in ([r[i][key] for r in rounds] for i in ids))
                    vals = [mean(r[i][key] for i in ids) for r in rounds]
                    writer.writerow((scene, selector, label, key, *(round(x, 5) for x in interval(vals)), span))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("--timing-rounds", type=int, default=25)
    parser.add_argument("--audit-rounds", type=int, default=3)
    args = parser.parse_args()
    summarize(Source(args.source), args.timing_rounds, args.audit_rounds, csv.writer(sys.stdout, lineterminator="\n"))
