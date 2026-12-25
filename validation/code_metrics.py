#!/usr/bin/env python3
"""Сторож порядка: метрики кода движка против стандарта docs/DEVELOPMENT.md, раздел 2.

  code_metrics.py          таблица: метрика, значение, порог; ниже — худшие нарушения
  code_metrics.py --all    все нарушения, а не пять худших
  code_metrics.py --json   одна строка JSON для журнала табло
  code_metrics.py --check  ошибка при любом нарушении: так в CI

Разбор C++ упрощённый: комментарии и строки вырезаются, функции и классы ищутся по скобкам.
Числа сравнимы между прогонами, но это не компилятор: макросы и шаблонные трюки он не видит.
"""
import json
import os
import posixpath
import re
import subprocess
import sys
import zlib
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parent.parent
SOURCES = ROOT / "validation" / "sources.txt"
FUNCTION_LINES, CLASS_LINES, PUBLIC_METHODS, LINE_LENGTH = 40, 300, 12, 120
# Методы с именами, как у std::vector, учить не надо: в счёт открытых методов класса они не входят.
STANDARD_METHODS = (r"begin|end|size|empty|data|front|back|clear|resize|reserve|assign|swap|push_back|emplace_back|"
                    r"pop_back|operator\[\]")
# Слои снизу вверх: файл может включать только заголовки своего слоя и ниже. Подкаталоги collision и dynamics
# стоят раздельно: формы и площадка контакта ниже тела, поиск пар и луч — выше тел и сочленений; острова ниже
# решателей, точный решатель стоит на расписании и пачках приближённого, а сами шаги мира — над ними.
LAYERS = ["math", "collision/broadphase", "collision/shapes", "collision/narrowphase", "body",
          "joints", "collision", "dynamics/islands", "dynamics/sequential_impulse", "dynamics/impacts",
          "dynamics/linkage", "dynamics/cone_solver", "dynamics", "world", "debug"]
VIOLATIONS = ("long_functions", "long_classes", "wide_classes", "upward_includes", "hidden_headers", "include_forms",
              "member_suffixes", "long_lines", "glued_statements", "silent_files", "foreign_names", "private_words",
              "lost_sources", "broken_links", "nameless_numbers")
# Чужие движки называют в комментариях, как источник; имя в нашем коде говорит, что делает код.
ENGINES = r"Box[23]D|box[23]d|ReactPhysics3D|RP3D|rp3d|Jolt|MuJoCo|PhysX|Rapier|Bepu"
# Слова из заметок разработчиков, которых читатель кода не знает: буквы вместо названий шагов и прежние имена папок.
PRIVATE_WORDS = r"[Шш]аг\w* [EGKMN]\b|\b[EGKMN]-шаг\w*|box_?step|BoxStep|event_driven|time_stepping"


def sources():
    files = sorted(f for folder in ("src", "include") for f in ROOT.glob(folder + "/**/*") if f.suffix in (".h", ".cpp"))
    return {f.relative_to(ROOT).as_posix(): f.read_text(encoding="utf-8") for f in files}


def strip(text):
    """Комментарии и строковые литералы — пробелами, с сохранением переводов строк."""
    blank = lambda m: re.sub(r"[^\n]", " ", m.group(0))
    return re.sub(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])\'', blank, text, flags=re.S)


# Порог вида 1e-9 без имени не говорит, что он значит и в каких единицах; исключение — значение поля настроек.
NAMELESS = re.compile(r"(?<![\w.])\d+(?:\.\d*)?e-\d+")


def namelessNumbers(files):
    """Малые числа, записанные прямо в выражении, а не именованной постоянной или полем с начальным значением."""
    isNamed = re.compile(r"\bconstexpr\b|^\s*(?:const\s+)?[\w:]+\s+\w+\s*=\s*(?:Real\()?[\d.]+e-\d+\)?;")
    return [(f"{path}:{i}", line.strip()) for path, text in files.items() for i, line in enumerate(strip(text).split("\n"), 1)
            if NAMELESS.search(line) and not isNamed.search(line)]


def functions(text):
    """(первая строка, число строк, имя) каждого определения функции вне других функций."""
    found, depth, head, line, start = [], 0, "", 1, None
    for ch in strip(text):
        line += ch == "\n"
        if ch == "{":
            bare = re.sub(r"\btemplate\s*<[^{}]*?>\s*(?=[\w:~\[])", " ", head)  # слово class в template<class T> — не класс
            if start is None and ")" in head and not re.search(r"\b(namespace|class|struct|enum|union)\b|=\s*$", bare.strip()):
                name = re.search(r"([~\w:]+|operator\S*)\s*$", head.split("(")[0])
                lead = head[:len(head) - len(head.lstrip())]  # пустые строки и комментарий над функцией
                start, opened, title = line - head.count("\n") + lead.count("\n"), depth, name.group(1) if name else "?"
            depth, head = depth + 1, ""
        elif ch == "}":
            depth, head = depth - 1, ""
            if start is not None and depth == opened:
                found.append((start, line - start + 1, title))
                start = None
        else:
            head = "" if ch == ";" else head + ch
    return found


def classes(text):
    """(имя, число строк определения, публичные методы) каждого класса и структуры заголовка."""
    text, found = strip(text), []
    for m in re.finditer(r"\b(class|struct)\s+(\w+)\s*(?:final\s*)?(?::[^{;()]*)?\{", text):
        depth, i = 1, m.end()
        while depth:
            depth += {"{": 1, "}": -1}.get(text[i], 0)
            i += 1
        body = text[m.end():i - 1]
        found.append((m.group(2), body.count("\n") + 1, publicMethods(body, m.group(2), m.group(1) == "struct")))
    return found


def publicMethods(body, name, isStruct):
    """Число открытых методов: то, чему надо научиться. Создание, копия, удаление и методы, как у std::vector, — не в счёт."""
    flat, depth = "", 0
    for ch in body:
        if ch == "{": depth += 1
        elif ch == "}":
            depth -= 1
            flat += ";" if depth == 0 else ""
        elif depth == 0: flat += ch
    flat = re.sub(r"<[^<>]*>", "", re.sub(r"<[^<>]*>", "", flat))
    parts = re.split(r"\b(public|private|protected)\s*:", flat)
    sections = [("public" if isStruct else "private", parts[0])] + list(zip(parts[1::2], parts[2::2]))
    statements = [s for access, text in sections if access == "public" for s in text.split(";")]
    isMethod = lambda s: re.search(r"(\w|operator\S+)\s*\(", s) and "=" not in s.split("(")[0].replace("operator=", "")
    isLifetime = re.compile(rf"\s*(?:(?:explicit|constexpr|inline)\s+)*~?{name}\s*\(|[^()]*\boperator=\s*\(")
    isStandard = re.compile(rf"[^()]*(?<![\w])(?:{STANDARD_METHODS})\s*\(")
    isOther = re.compile(r"\s*(using|friend|typedef)\b")
    return sum(1 for s in statements if isMethod(s) and not (isOther.match(s) or isLifetime.match(s) or isStandard.match(s)))


def layerOf(path):
    """Самый глубокий каталог файла, названный в LAYERS: collision/narrowphase/patch — слой collision/narrowphase."""
    parts = re.sub(r"^(?:include|src)/", "", path).split("/")[:-1]
    return next("/".join(parts[:n]) for n in range(len(parts), 0, -1) if "/".join(parts[:n]) in LAYERS)


def upwardIncludes():
    rank = {name: i for i, name in enumerate(LAYERS)}
    listed = [f for root in ("src", "include") for f in ROOT.glob(root + "/*/**/*") if f.suffix in (".h", ".cpp")]
    found = []
    for file in sorted(listed):
        path = file.relative_to(ROOT).as_posix()
        for opened, closed in re.findall(r'#include\s*(?:<([\w/]+\.h)>|"([\w/]+\.h)")', file.read_text(encoding="utf-8")):
            header = "include/" + opened if opened else "src/" + closed if "/" in closed else ""
            if header and (ROOT / header).is_file() and rank[layerOf(header)] > rank[layerOf(path)]:
                found.append((path, opened or closed))
    return found


INCLUDE = re.compile(r'#\s*include\s*(?:<([\w./]+\.h)>|"([\w./]+\.h)")')


def hiddenHeaders(files):
    """В include/ лежит ровно то, что тянет <physics.h>; остальное — внутренности, их место в src/ рядом со своим .cpp."""
    opened, queue = set(), ["physics.h"]
    while queue:
        header = queue.pop()
        if header in opened or f"include/{header}" not in files: continue
        opened.add(header)
        queue += [m.group(1) or m.group(2) for m in INCLUDE.finditer(files[f"include/{header}"])]
    return [(path,) for path in files if path.startswith("include/") and path[len("include/"):] not in opened]


def includeForms(files):
    """Открытый заголовок включают как <раздел/Имя.h>, закрытый — "Имя.h" из своей папки и "раздел/Имя.h" из чужой."""
    found = []
    for path, text in files.items():
        folder = posixpath.dirname(path)
        for m in INCLUDE.finditer(text):
            angled, quoted = m.groups()
            name = angled or quoted
            isOpen, isClosed = f"include/{name}" in files, f"src/{name}" in files or f"{folder}/{name}" in files
            isNeighbour = posixpath.dirname(f"src/{name}") == folder and "/" in name
            if (quoted and isOpen) or (angled and isClosed and not isOpen) or (quoted and isNeighbour) or \
               (quoted and not isOpen and not isClosed):
                found.append((f"{path}:{text.count(chr(10), 0, m.start()) + 1}", m.group(0)))
    return found


def privateWords(files):
    return [(f"{path}:{line}", hit) for path, text in files.items()
            for line, row in enumerate(text.split("\n"), 1) for hit in re.findall(PRIVATE_WORDS, row)]


def memberSuffixes():
    """Закрытое поле класса — m_имя, не имя_ (docs/DEVELOPMENT.md, «Имена»)."""
    listed = subprocess.check_output(["git", "ls-files", "src", "include", "gpu"], cwd=ROOT, text=True).split()
    found = []
    for name in (n for n in listed if n.endswith((".h", ".cpp", ".cu"))):
        for line, text in enumerate(strip((ROOT / name).read_text(encoding="utf-8")).split("\n"), 1):
            found += [(f"{name}:{line}", hit) for hit in re.findall(r"\b[a-z][A-Za-z0-9]*_\b", text)]
    return found


def longLines(files):
    return [(f"{path}:{line}", len(row)) for path, text in files.items()
            for line, row in enumerate(text.split("\n"), 1) if len(row) > LINE_LENGTH]


def commaParts(statement):
    """Части команды между запятыми верхнего уровня: скобки и списки шаблонов — одно целое."""
    previous = None
    while previous != statement:  # списки шаблонов — от внутренних к внешним
        previous = statement
        statement = re.sub(r"(?<=\w)<([\w\s:,*&()/+\0]*)>(?=\s*(?:[({:;,)>&*]|\w|$))", lambda m: "\0" * len(m.group(0)), statement)
    parts, depth = [""], 0
    for ch in statement:
        depth += {"(": 1, "[": 1, "{": 1, ")": -1, "]": -1, "}": -1}.get(ch, 0)
        if ch == "," and depth == 0: parts.append("")
        else: parts[-1] += ch
    return parts


def statements(code):
    """(место, текст) каждой команды, которую кончает точка с запятой; тело в фигурных скобках — отдельные команды."""
    body = re.compile(r"(?:\)|\b(?:else|do|try|const|noexcept|override|final|mutable)|\)\s*->\s*[\w:<>,&*\s]+|\)\s*:\s[^;]*\}|"
                      r"(?:^|[;{}\s>])(?:namespace|struct|class|enum|union|extern)\b[^;{}()=]*|^)\s*$")
    function = re.compile(r"\[[&=\w,\s*]*\]\s*(?:\([^{}]*\))?\s*(?:mutable)?\s*(?:->[^;{}]*)?$")  # лямбда — часть своей команды
    start, depth, opened = 0, 0, []
    for at, ch in enumerate(code):
        if ch in "([": depth += 1
        elif ch in ")]": depth -= 1
        elif ch == "{":
            head = code[start:at].rstrip()
            inner = function.search(head)
            opened.append((start if inner else None, depth) if inner or body.search(head) else None)
            if opened[-1] is None: depth += 1
            else: start, depth = at + 1, 0
        elif ch == "}" and opened:
            before = opened.pop()
            if before is None: depth -= 1
            else: start, depth = at + 1 if before[0] is None else before[0], before[1]
        elif ch == ";" and depth == 0:
            text = code[start:at]
            yield start + len(text) - len(text.lstrip()), text.strip()
            start = at + 1


def gluedStatements(files):
    """Две команды через запятую: `a = 1, b = 2;`. Родня с простыми значениями — `Real y = 0, z = 0;` — не в счёт."""
    value = r"-?(?:[\d.]+f?|\w+\(-?[\d.]*(?:e-?\d+)?f?\)|true|false|nullptr|k[A-Z]\w*|\{[^{}]*\})"
    plain = re.compile(rf"[&*\s]*\w+(?:\[[^\]]*\])*\s*(?:=\s*{value}|\{{[^{{}}]*\}}|:\s*\d+)?\s*")
    other = re.compile(r"\s*(?:using|typedef|template|friend|struct|class|enum|namespace|extern|static_assert|case|default)\b")
    label = re.compile(r"^\s*(?:public|private|protected|default|case [^:?]+)\s*:(?!:)")
    found = []
    for path, text in files.items():
        code = re.sub(r"(?m)^[ \t]*#(?:.*\\\n)*.*$", lambda m: re.sub(r"[^\n]", " ", m.group(0)), strip(text))
        for at, statement in statements(code):
            parts = commaParts(label.sub("", statement))
            if len(parts) == 1 or other.match(statement): continue
            if all(plain.fullmatch(p) for p in parts[1:]) and re.match(r"[^=(]*[\w>&*\0]\s+[&*]*\w", parts[0]): continue
            found.append((f"{path}:{code.count(chr(10), 0, at) + 1}", " ".join(statement.split())[:80]))
    return found


def silentFiles(files):
    """Файл начинает с рассказа, что в нём и зачем. У .cpp со своим заголовком рассказ — в заголовке."""
    found = []
    for path, text in files.items():
        name = posixpath.basename(path)
        if name.endswith(".cpp") and any(posixpath.basename(p) == name[:-3] + "h" for p in files): continue
        rows = [row.strip() for row in text.split("\n")]
        rows = [r for r in rows if r and not re.match(r"#(?:pragma once|include)\b|namespace [\w:]*\s*\{$", r)]
        if not rows or not rows[0].startswith("//"): found.append((path,))
    return found


def foreignNames(files):
    return [(f"{path}:{line}", hit) for path, text in files.items()
            for line, row in enumerate(strip(text).split("\n"), 1) for hit in re.findall(rf"\w*(?:{ENGINES})\w*", row)]


def lostSources(files):
    """Чужой опыт, названный в коде, уборка не теряет: каждая строка validation/sources.txt встречается в комментариях."""
    remarks = "\n".join(m.group(0) for text in files.values() for m in re.finditer(r"//[^\n]*", text))
    named = SOURCES.read_text(encoding="utf-8").splitlines()
    return [(name,) for name in named if not name.startswith("#") and name not in remarks]


def brokenLinks():
    """Локальная ссылка должна вести к файлу или каталогу, доступному читателю репозитория."""
    listed = subprocess.check_output(["git", "ls-files", "-z", "--cached"], cwd=ROOT)
    if not listed:  # Измерители распаковывают снимок в новый git-каталог без индекса.
        listed = subprocess.check_output(["git", "ls-files", "-z", "--others", "--exclude-standard"], cwd=ROOT)
    files = {name for name in os.fsdecode(listed).split("\0") if name and (ROOT / name).is_file()}
    targets = files | {parent.as_posix() for name in files for parent in Path(name).parents}
    links = re.compile(r'\]\(\s*(?:<([^>\n]+)>|([^\s)]+))(?:\s+["\'][^\n]*?["\'])?\s*\)')
    found = []
    for doc in sorted(name for name in files if name.endswith(".md")):
        for match in links.finditer((ROOT / doc).read_text(encoding="utf-8")):
            target = match.group(1) or match.group(2)
            url = urlsplit(target)
            if url.scheme or url.netloc or not url.path:
                continue
            path = posixpath.normpath(posixpath.join(posixpath.dirname(doc), unquote(url.path)))
            if path not in targets:
                found.append((doc, target))
    return found


def measure():
    files = sources()
    lengths = {(p, start, name): n for p, t in files.items() for start, n, name in functions(t)}
    classLines = {}
    for p, t in files.items():
        for name, n, _ in classes(t) if p.endswith(".h") else []:
            classLines[name] = classLines.get(name, 0) + n
    for (p, start, name), n in lengths.items():
        owner = name.split("::")[-2] if "::" in name else None
        if owner in classLines and p.endswith(".cpp"):
            classLines[owner] += n
    wide = sorted(((m, c, p) for p, t in files.items() if p.endswith(".h") for c, _, m in classes(t) if m > PUBLIC_METHODS), reverse=True)
    text = "".join(files.values()).encode("utf-8")
    return {
        "lines": sum(t.count("\n") for t in files.values()),
        "khat": round(len(zlib.compress(text, 9)) / len(text), 3),
        "functions": len(lengths),
        "long_functions": sorted(((n, f"{p}:{s}", name) for (p, s, name), n in lengths.items() if n > FUNCTION_LINES), reverse=True),
        "long_classes": sorted(((n, c) for c, n in classLines.items() if n > CLASS_LINES), reverse=True),
        "wide_classes": wide,
        "upward_includes": sorted(upwardIncludes()),
        "hidden_headers": hiddenHeaders(files),
        "include_forms": includeForms(files),
        "member_suffixes": memberSuffixes(),
        "long_lines": longLines(files),
        "glued_statements": gluedStatements(files),
        "silent_files": silentFiles(files),
        "foreign_names": foreignNames(files),
        "private_words": privateWords(files),
        "lost_sources": lostSources(files),
        "broken_links": brokenLinks(),
        "nameless_numbers": namelessNumbers(files),
    }


def report(m, everything):
    rows = [("строк в движке", m["lines"], "меньше — лучше"),
            ("K̂ = gzip / исходник", m["khat"], "больше — плотнее"),
            (f"функций длиннее {FUNCTION_LINES} строк", len(m["long_functions"]), f"0 из {m['functions']}"),
            (f"классов длиннее {CLASS_LINES} строк", len(m["long_classes"]), "0"),
            (f"классов с публичными методами > {PUBLIC_METHODS}", len(m["wide_classes"]), "0"),
            ("включений вверх по слоям", len(m["upward_includes"]), "0"),
            ("закрытых заголовков в include/", len(m["hidden_headers"]), "0"),
            ("включений не того вида", len(m["include_forms"]), "0"),
            ("полей имя_ вместо m_имя", len(m["member_suffixes"]), "0"),
            (f"строк длиннее {LINE_LENGTH} знаков", len(m["long_lines"]), "0"),
            ("команд, склеенных запятой", len(m["glued_statements"]), "0"),
            ("файлов без рассказа в начале", len(m["silent_files"]), "0"),
            ("чужих движков в именах", len(m["foreign_names"]), "0"),
            ("слов из внутренних заметок", len(m["private_words"]), "0"),
            ("пропавших ссылок на авторов", len(m["lost_sources"]), "0"),
            ("битых ссылок в *.md", len(m["broken_links"]), "0"),
            ("малых чисел без имени", len(m["nameless_numbers"]), "0")]
    for title, value, goal in rows:
        print(f"{title:38s} {value:>8}   {goal}")
    limit = None if everything else 5
    for key in VIOLATIONS:
        for item in m[key][:limit]:
            print(f"  {key:16s} " + "  ".join(str(x) for x in item))


if __name__ == "__main__":
    metrics = measure()
    if "--json" in sys.argv:
        print(json.dumps(metrics, ensure_ascii=False))
    else:
        report(metrics, "--all" in sys.argv)
    # Храповик: достигнутое нельзя потерять. С --check нарушение стандарта — ошибка сборки.
    broken = sum(len(metrics[key]) for key in VIOLATIONS)
    if "--check" in sys.argv and broken:
        print(f"стандарт кода нарушен: {broken}")
        sys.exit(1)
