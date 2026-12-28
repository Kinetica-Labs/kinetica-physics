#!/usr/bin/env python3
"""Код в книге берётся из движка, а не переписывается руками: так книга не может разойтись с кодом.

    python3 docs/book_code.py          вставить в главы свежий код
    python3 docs/book_code.py --check  ошибка, если хоть один отрывок в главе не совпадает с кодом (так в ctest)

В главе отрывок помечается парой строк:

    <!-- код: src/math/Transform.hpp | inline Transform operator* -->
    <!-- конец кода -->

Между ними скрипт ставит ссылку на файл и отрывок: строку, где впервые встречается текст после «|», вместе с
комментарием прямо над ней и телом до парной закрывающей скобки. Текст должен встречаться в файле ровно один раз.
"""
import pathlib
import re
import sys

BOOK = pathlib.Path(__file__).resolve().parent
ROOT = BOOK.parent
MARK = re.compile(r"(<!-- код: (?P<path>[^|]+?) \| (?P<anchor>.+?) -->\n)(?P<old>.*?)(<!-- конец кода -->)", re.S)


def excerpt(path, anchor):
    """Комментарий над строкой с anchor и сама определённая ею сущность до конца тела."""
    lines = (ROOT / path).read_text(encoding="utf-8").split("\n")
    hits = [index for index, line in enumerate(lines) if anchor in line]
    if len(hits) != 1:
        raise SystemExit(f"{path}: «{anchor}» встречается {len(hits)} раз, нужен ровно один")
    first = last = hits[0]
    while first > 0 and lines[first - 1].strip().startswith("//"):
        first -= 1
    depth, opened = 0, False
    for last in range(hits[0], len(lines)):
        depth += lines[last].count("{") - lines[last].count("}")
        opened |= "{" in lines[last]
        if (opened and depth <= 0) or (not opened and lines[last].rstrip().endswith(";")):
            break
    block = lines[first:last + 1]
    indent = min(len(line) - len(line.lstrip()) for line in block if line.strip())
    return "\n".join(line[indent:] for line in block)


def render(match):
    path, anchor = match["path"].strip(), match["anchor"].strip()
    body = f"\n[`{path}`](../{path})\n\n```cpp\n{excerpt(path, anchor)}\n```\n\n"
    return match.group(1) + body + match.group(5)


def main():
    check = "--check" in sys.argv
    stale = []
    for chapter in sorted(BOOK.glob("*.md")):
        text = chapter.read_text(encoding="utf-8")
        fresh = MARK.sub(render, text)
        if fresh != text:
            stale.append(chapter.name)
            if not check:
                chapter.write_text(fresh, encoding="utf-8")
    if check and stale:
        raise SystemExit("код в главах устарел: " + ", ".join(stale) + " — выполните python3 docs/book_code.py")
    print(("обновлены: " + ", ".join(stale)) if stale else "все отрывки совпадают с кодом")


if __name__ == "__main__":
    main()
