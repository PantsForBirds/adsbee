#!/usr/bin/env python3
"""Fails if a global reads another file's global object while the globals are being constructed.

C++ constructs the globals of different files in no fixed order, so a value or reference copied out of another global can
come from an object that doesn't exist yet. Within one file the order is the order of definition. This looks at what runs
before main(): initializers of globals, and default member initializers of the classes that globals are made of. Function
and constructor bodies are left out. The way out is a function that builds the object on first use
(ADSBeeServer::GetAircraftDictionary()).

usage: check_static_init.py [FIRMWARE_DIR]
A line that is safe for another reason ends with  // static-init-ok: <reason>
"""
import re
import sys
from pathlib import Path

SOURCE_DIRS = ("common", "adsbee_1090/esp/main", "adsbee_1090/pico/application", "adsbee_1090/ti/sub_ghz_radio",
               "adsbee_1421/ti", "adsbee_1421/programmer")
SUFFIXES = (".cc", ".cpp", ".hh", ".hpp")
SKIP_PARTS = {"build", "host_test", "target_test", "test", "syscfg", "smartrf"}
OK_MARK = "static-init-ok:"
EXTERN_OBJECT = re.compile(r"^\s*extern\s+(?!\"C\"|const\s+(?:u?int|char|float|bool))[A-Za-z_][\w:<>, ]*?&?\s+(\w+)\s*;",
                           re.M)


def blank(match):
    """Spaces of the same shape, so that offsets and line numbers stay right."""
    return re.sub(r"[^\n]", " ", match.group(0))


def strip_comments_and_strings(text):
    pattern = r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\''
    text = re.sub(pattern, blank, text, flags=re.S)
    return re.sub(r"^[ \t]*#(?:[^\n\\]|\\.|\\\n)*", blank, text, flags=re.M)


def matching_brace(text, start):
    depth = 0
    for i in range(start, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return i
    return len(text) - 1


def declarations(text, start=0, end=None, owner=None):
    """(offset, text, innermost class or None) of each declaration that isn't a function body, in namespaces and classes too."""
    end = len(text) if end is None else end
    begin, parens, i = start, 0, start
    while i < end:
        c = text[i]
        if c in "([":
            parens += 1
        elif c in ")]":
            parens -= 1
        elif c == ";" and parens == 0:
            yield begin, text[begin:i], owner
            begin = i + 1
        elif c == ":" and parens == 0 and re.fullmatch(r"\s*(public|private|protected)\s*", text[begin:i]):
            begin = i + 1
        elif c == "{" and parens == 0:
            head, close = text[begin:i], matching_brace(text, i)
            if re.search(r"\benum\b", head) and "=" not in head:
                pass
            elif re.search(r"\b(namespace|class|struct|union)\b|\bextern\s*$", head) and "=" not in re.sub(r"<[^<>]*>", "", head):
                named = re.search(r"\b(?:class|struct|union)\s+(?:__attribute__\s*\(\(\w+\)\)\s*|alignas\([^)]*\)\s*)?(\w+)", head)
                yield from declarations(text, i + 1, close, named.group(1) if named else owner)
            elif re.search(r"(\)|\bconst|\bnoexcept|\boverride|\bfinal)\s*$", head) or \
                    re.search(r"\)\s*(const\s*)?(noexcept\s*)?(->[^=]*|:[^:].*)$", head, re.S):
                begin = i = close + 1  # A function body.
                continue
            else:
                i = close + 1  # Part of an initializer.
                continue
            i = close + 1
            begin = i
            continue
        i += 1


def initializer(declaration):
    """The part of a variable's declaration that is evaluated, or an empty string."""
    if re.match(r"\s*(using|typedef|template|friend|static_assert|extern|return|class|struct|enum|namespace)\b", declaration):
        return ""
    match = re.search(r"[={(]", re.sub(r"<[^<>;]*>", lambda m: " " * len(m.group(0)), declaration))
    return declaration[match.start():] if match else ""


def constructed_types(declaration):
    """Class names a variable's declaration constructs: its own type, unless it is a pointer or reference, and T in = T(...)."""
    if re.match(r"\s*(using|typedef|template|friend|static_assert|extern|return)\b", declaration):
        return set()
    match = re.match(r"([^=({]*?)\b\w+\s*(\[[^\]]*\]\s*)?($|[=({])", re.sub(r"\s+", " ", declaration))
    head = match.group(1) if match else ""
    types = set() if re.search(r"[*&]\s*$", head) else set(re.findall(r"\b\w+\b(?!\s*::)", head))
    return types | set(re.findall(r"[=({,]\s*(?:\w+::)*(\w+)\s*[({]", declaration))


def product_of(name):
    """Files of different products are never linked together; common/ goes with each of them."""
    match = re.match(r"adsbee_1090/(esp|pico|ti)|adsbee_1421/(ti|programmer)", name)
    return match.group(0) if match else None


def find_problems(files):
    """files: {name: text}. Returns sorted [(name, line, global, declaration, where it goes wrong)]."""
    code = {name: strip_comments_and_strings(text) for name, text in files.items()}
    parsed = {name: list(declarations(text)) for name, text in code.items()}
    problems = set()
    for product in {product_of(name) for name in files} - {None} or {None}:
        names = [name for name in files if product_of(name) in (None, product)]
        problems |= find_product_problems(names, files, code, parsed)
    return sorted(problems)


def find_product_problems(names, files, code, parsed):
    objects = {m.group(1) for name in names for m in EXTERN_OBJECT.finditer(code[name])}
    if not objects:
        return set()
    # Where each object is defined, which globals each class is part of, and which classes hold a class.
    defined, made_of, holders = {}, {}, {}
    for name in names:
        for offset, declaration, owner in parsed[name]:
            words = constructed_types(declaration)
            if owner:
                for word in words:
                    holders.setdefault(word, set()).add(owner)
            elif not re.match(r"\s*(using|typedef|template|friend|static_assert|extern)\b", declaration):
                match = re.match(r"[^=({]*?(\w+)\s*(?:$|[=({\[])", declaration)
                if match and match.group(1) in objects and "(" not in declaration[:match.start(1)]:
                    defined.setdefault(match.group(1), (name, offset))
                for word in words:
                    made_of.setdefault(word, set()).add((name, offset))

    def globals_with(owner):
        seen, todo, found = set(), [owner], set()
        while todo:
            word = todo.pop()
            if word not in seen:
                seen.add(word)
                found |= made_of.get(word, set())
                todo += holders.get(word, set())
        return found

    use = re.compile(r"(?<![\w.>:])(%s)\s*(?:\.|->)\s*\w" % "|".join(sorted(objects)))
    problems = set()
    for name in names:
        lines = files[name].splitlines()
        for offset, declaration, owner in parsed[name]:
            init = initializer(declaration)
            match = use.search(init)
            if match is None or re.match(r"[=({][\s&(]*\[", init):  # A lambda's body runs later.
                continue
            source = defined.get(match.group(1))
            if source is None:
                continue  # Declared but never defined: only its compile-time constants are used, or it wouldn't link.
            users = globals_with(owner) if owner else {(name, offset)}
            late = sorted(user[0] for user in users if user[0] != source[0] or user[1] < source[1])
            first = code[name].count("\n", 0, offset + len(declaration) - len(declaration.lstrip())) + 1
            last = code[name].count("\n", 0, offset + len(declaration)) + 1
            if late and not any(OK_MARK in line for line in lines[first - 1:last]):
                problems.add((name, first, match.group(1), " ".join(declaration.split())[:200],
                              f"{match.group(1)} is defined in {source[0]}, used by a global in {late[0]}"))
    return problems


def read_tree(root):
    files = {}
    for directory in SOURCE_DIRS:
        for path in sorted((root / directory).rglob("*")):
            if path.suffix in SUFFIXES and not SKIP_PARTS & set(path.relative_to(root).parts):
                files[str(path.relative_to(root))] = path.read_text(errors="replace")
    return files


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
    files = read_tree(root)
    if not files:
        sys.exit(f"No sources under {root}")
    problems = find_problems(files)
    for name, line, global_name, declaration, why in problems:
        print(f"{name}:{line}: reads '{global_name}', which may not be constructed yet ({why}):\n    {declaration}")
    print(f"{len(files)} files, {len(problems)} problem(s).")
    sys.exit(1 if problems else 0)


if __name__ == "__main__":
    main()
