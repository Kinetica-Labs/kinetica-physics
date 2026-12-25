"""Переломы ряда скорости по коммитам (клетка С1): где время кадра изменилось больше шума.

Вход — строки `speed_history` файла данных: время кадра коммита в каждом круге замера (круг — все коммиты подряд, вперемежку).
Соседние коммиты сравниваются парами по кругам: d = ln(t_новый / t_прежний), среднее и интервал Стьюдента с поправкой
Бонферрони на число сравнений ряда. Перелом — интервал не накрывает ноль и изменение больше порога.

    python validation/studies/speed_history.py [файл данных] [порог, %]     печатает строки `speed_step` (JSON)
"""
import json
import math
import sys
from pathlib import Path

from scipy import stats

DATA = Path(__file__).resolve().parents[2] / "docs/reports/data/verification-2026-12-03.jsonl"


def series(path):
    """{ряд: {(№, sha): {круг: мс}}} — только удавшиеся прогоны."""
    found = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        row = json.loads(line)
        if row.get("kind") == "speed_history" and "ms_frame" in row:
            found.setdefault(row["series"], {}).setdefault((row["index"], row["sha"]), {})[row["round"]] = row["ms_frame"]
    return found


def compare(before, after, comparisons):
    """Изменение времени кадра, %, и его интервал: парные отношения по общим кругам, Стьюдент, уровень 0,05 / comparisons."""
    ratios = [math.log(after[k] / before[k]) for k in sorted(set(before) & set(after))]
    mean = sum(ratios) / len(ratios)
    spread = math.sqrt(sum((r - mean) ** 2 for r in ratios) / (len(ratios) - 1))
    half = stats.t.ppf(1 - 0.025 / comparisons, len(ratios) - 1) * spread / math.sqrt(len(ratios))
    return tuple(100 * (math.exp(v) - 1) for v in (mean, mean - half, mean + half))


def steps(commits, threshold):
    """Сравнение каждой пары соседних коммитов ряда; step — перелом больше порога."""
    order = sorted(commits)
    for before, after in zip(order, order[1:]):
        change, low, high = compare(commits[before], commits[after], len(order) - 1)
        yield {"from_index": before[0], "from_sha": before[1], "to_index": after[0], "to_sha": after[1], "change_pct": round(change, 2),
               "low_pct": round(low, 2), "high_pct": round(high, 2), "step": low * high > 0 and abs(change) > threshold}


if __name__ == "__main__":
    threshold = float(sys.argv[2]) if len(sys.argv) > 2 else 3
    for name, commits in sorted(series(sys.argv[1] if len(sys.argv) > 1 else DATA).items()):
        for row in steps(commits, threshold):
            print(json.dumps({"kind": "speed_step", "series": name, **row}, ensure_ascii=False))
