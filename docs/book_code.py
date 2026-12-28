#!/usr/bin/env python3
"""Книга не может разойтись с кодом: сценарий сверяет с движком каждый отрывок и каждую ссылку.

    python3 docs/book_code.py          вставить в главы свежий код и указатель файлов
    python3 docs/book_code.py --check  ошибка, если отрывок не совпадает с кодом или ссылка никуда не ведёт

Отрывок без пометок сверяется с файлом, на который ссылается строка над ним: каждый его кусок между пустыми строками
обязан стоять в файле подряд, отступы не важны. Отрывок с пометками сценарий вставляет сам:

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
INDEX = re.compile(r"(<!-- указатель кода -->\n).*?(<!-- конец указателя -->)", re.S)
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


def without_indents(text):
    return "\n" + "\n".join(line.strip() for line in text.split("\n") if line.strip()) + "\n"


def wrong_excerpts(chapter, text):
    """Куски кода, которых нет в файле, названном в последней ссылке перед ними."""
    path = None
    for match in re.finditer(r"\]\(\.\./(?P<path>[^)#]+)\)|```cpp\n(?P<code>.*?)```", text, re.S):
        if match["path"]:
            path = ROOT / match["path"]
            continue
        if path is None or not path.is_file():
            yield f"{chapter.name}: над отрывком нет ссылки на файл"
            continue
        source = without_indents(path.read_text(encoding="utf-8"))
        for piece in re.split(r"\n\s*\n", match["code"].strip()):
            if without_indents(piece) not in source:
                yield f"{chapter.name}: нет в {path.relative_to(ROOT)}: {piece.strip().splitlines()[0]}"


def anchors(path):
    """Якоря заголовков, как их делает GitHub: строчные буквы, пробел — дефис, знаки препинания выброшены."""
    text = re.sub(r"```.*?```", "", path.read_text(encoding="utf-8"), flags=re.S)
    titles = re.findall(r"^#+ (.+)$", text, re.M)
    return {re.sub(r"[^\w\- ]", "", title.lower()).replace(" ", "-") for title in titles}


def broken_links(chapter, text):
    prose = re.sub(r"```.*?```", "", text, flags=re.S)
    for link in re.findall(r"\]\(([^)\s]+)\)", prose):
        if link.startswith("http"):
            continue
        name, _, anchor = link.partition("#")
        target = (chapter.parent / name) if name else chapter
        if not target.exists():
            yield f"{chapter.name}: ссылка в никуда: {link}"
        elif anchor and anchor not in anchors(target):
            yield f"{chapter.name}: нет такого раздела: {link}"


def code_index():
    """Таблица «файл движка — главы, где показан его код»."""
    shown = {}
    for chapter in sorted(BOOK.glob("[0-9]-*.md")):
        text = chapter.read_text(encoding="utf-8")
        for path in re.findall(r"\]\(\.\./([^)#]+)\)\n\n```cpp", text):
            shown.setdefault(path, []).append(f"[{chapter.name[0]}]({chapter.name})")
    rows = [f"| [`{path}`](../{path}) | {', '.join(dict.fromkeys(links))} |" for path, links in sorted(shown.items())]
    return "\n| Файл | Глава |\n|---|---|\n" + "\n".join(rows) + "\n\n"


def render(match):
    path, anchor = match["path"].strip(), match["anchor"].strip()
    body = f"\n[`{path}`](../{path})\n\n```cpp\n{excerpt(path, anchor)}\n```\n\n"
    return match.group(1) + body + match.group(5)


def main():
    check = "--check" in sys.argv
    stale, wrong = [], []
    for chapter in sorted(BOOK.glob("*.md")):
        text = chapter.read_text(encoding="utf-8")
        fresh = MARK.sub(render, text)
        fresh = INDEX.sub(lambda mark: mark.group(1) + code_index() + mark.group(2), fresh)
        wrong += [*wrong_excerpts(chapter, fresh), *broken_links(chapter, fresh)]
        if fresh != text:
            stale.append(chapter.name)
            if not check:
                chapter.write_text(fresh, encoding="utf-8")
    if wrong:
        raise SystemExit("\n".join(wrong))
    if check and stale:
        raise SystemExit("код в главах устарел: " + ", ".join(stale) + " — выполните python3 docs/book_code.py")
    print(("обновлены: " + ", ".join(stale)) if stale else "все отрывки совпадают с кодом, все ссылки ведут куда надо")


if __name__ == "__main__":
    main()
