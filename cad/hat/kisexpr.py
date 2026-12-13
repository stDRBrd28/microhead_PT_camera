# -*- coding: utf-8 -*-
"""Tiny S-expression reader/writer for KiCad files (enough for symbols / schematics)."""
import re
import copy


class Q(str):
    """A quoted string atom. The value is the *raw* (escaped) text between the quotes."""


def esc(s):
    return Q(s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n"))


_TOK = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()"]+')


def parse(text):
    stack = [[]]
    for m in _TOK.finditer(text):
        t = m.group(0)
        if t == "(":
            stack.append([])
        elif t == ")":
            x = stack.pop()
            stack[-1].append(x)
        elif t[0] == '"':
            stack[-1].append(Q(t[1:-1]))
        else:
            stack[-1].append(t)
    return stack[0][0] if len(stack[0]) == 1 else stack[0]


def _atom(a):
    if isinstance(a, Q):
        return '"%s"' % a
    if isinstance(a, float):
        s = ("%.4f" % a).rstrip("0").rstrip(".")
        return "0" if s in ("-0", "") else s
    return str(a)


def dump(x, ind=0):
    """Pretty-print: short lists on one line, long ones broken per child list."""
    if not isinstance(x, list):
        return _atom(x)
    flat = "(" + " ".join(dump(c, 0) if isinstance(c, list) else _atom(c) for c in x) + ")"
    if len(flat) + ind <= 110 and "\n" not in flat:
        return flat
    head, rest = [], []
    for c in x:
        (rest if (isinstance(c, list) or rest) else head).append(c)
    s = "(" + " ".join(_atom(c) for c in head)
    for c in rest:
        s += "\n" + "\t" * (ind + 1) + (dump(c, ind + 1) if isinstance(c, list) else _atom(c))
    return s + "\n" + "\t" * ind + ")"


def find(x, key):
    for c in x:
        if isinstance(c, list) and c and c[0] == key:
            return c
    return None


def find_all(x, key):
    return [c for c in x if isinstance(c, list) and c and c[0] == key]


def top_symbols(lib):
    return {c[1]: c for c in lib if isinstance(c, list) and c and c[0] == "symbol"}


def flatten(lib_syms, name):
    """Return a deep copy of symbol `name` with any (extends ...) resolved."""
    s = copy.deepcopy(lib_syms[name])
    ext = find(s, "extends")
    if ext is None:
        return s
    base = flatten(lib_syms, ext[1])
    props = {p[1]: p for p in find_all(s, "property")}
    out = [base[0], Q(name)]
    for c in base[2:]:
        if isinstance(c, list) and c and c[0] == "property" and c[1] in props:
            out.append(props.pop(c[1]))
        elif isinstance(c, list) and c and c[0] == "symbol":
            sub = copy.deepcopy(c)
            sub[1] = Q(re.sub(r"^.*(_\d+_\d+)$", name + r"\1", str(c[1])))
            out.append(sub)
        else:
            out.append(c)
    for p in props.values():           # properties only in the derived symbol
        out.insert(2, p)
    return out


def pins(sym):
    """[(number, name, etype, x, y, angle, length, hidden)] of units 0 and 1."""
    res = []
    for sub in find_all(sym, "symbol"):
        m = re.match(r".*_(\d+)_(\d+)$", str(sub[1]))
        if m and int(m.group(1)) not in (0, 1):
            continue
        for p in find_all(sub, "pin"):
            at = find(p, "at")
            ln = find(p, "length")
            nm = find(p, "name")
            nu = find(p, "number")
            hid = any((c == "hide") or (isinstance(c, list) and c[:2] == ["hide", "yes"]) for c in p)
            res.append((str(nu[1]), str(nm[1]), p[1], float(at[1]), float(at[2]),
                        float(at[3]) if len(at) > 3 else 0.0, float(ln[1]), hid))
    return res
