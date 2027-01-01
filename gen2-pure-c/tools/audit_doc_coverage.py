#!/usr/bin/env python3
"""Deterministic documentation-coverage audit for Gen 2 VCU src/*.c and include/*.h.

Categories
  FUNC_DEF   : function definitions in src/*.c (static and extern)
  API_DECL   : function declarations (prototypes) in include/*.h
  KEY_MACRO  : object-like #define calibration/config constants in include/*.h and src/*.c
               (include guards excluded)

A function/declaration is DOCUMENTED when a comment block (/* */ or consecutive //)
ends on the line immediately above it (blank lines not allowed in between), or a
trailing comment sits on the signature line / its opening line.
A macro is DOCUMENTED when it has a trailing comment on its own line, or the
immediately preceding line is a comment.
BOILERPLATE flags docblocks that contain generic auto-generated phrases.
"""
import re, sys, os, json, glob

BOILER = [
    "Validated input/state parameter",
    "Computed physical value, status code, or boolean validity flag",
    "Execute ",
    "Deterministic bounded-time ISO C99 routine",
    "Compute physical engineering quantity via bounded interpolation",
    "Initialize module state and deterministic safe-default outputs",
]

def strip_strings(line):
    return re.sub(r'"(?:\\.|[^"\\])*"', '""', re.sub(r"'(?:\\.|[^'\\])*'", "''", line))

def classify_lines(text):
    """Return list of (code, comment_only, has_comment) per line, tracking block comments."""
    out = []
    in_block = False
    for raw in text.split("\n"):
        line = strip_strings(raw)
        code = []
        has_comment = False
        i = 0
        while i < len(line):
            if in_block:
                has_comment = True
                j = line.find("*/", i)
                if j < 0:
                    i = len(line)
                else:
                    in_block = False
                    i = j + 2
            else:
                if line.startswith("/*", i):
                    in_block = True
                    has_comment = True
                    i += 2
                elif line.startswith("//", i):
                    has_comment = True
                    i = len(line)
                else:
                    code.append(line[i])
                    i += 1
        code_s = "".join(code)
        out.append((code_s, has_comment and code_s.strip() == "", has_comment, raw))
    return out

CTRL = {"if", "for", "while", "switch", "return", "sizeof", "else", "do", "case"}

def find_functions(path, want_defs):
    text = open(path, encoding="utf-8").read()
    L = classify_lines(text)
    res = []
    n = len(L)
    i = 0
    depth = 0
    while i < n:
        code = L[i][0]
        if depth == 0 and not code.lstrip().startswith("#"):
            # gather a candidate signature starting at top-level
            if re.match(r"^\s*(static\s+|inline\s+|extern\s+)*[A-Za-z_][\w\s\*]*\b[A-Za-z_]\w*\s*\(", code) and not re.match(r"^\s*(typedef|struct|enum|union)\b", code):
                # accumulate until we see ')' followed by '{' or ';' at top level
                j = i
                buf = ""
                paren = 0
                started = False
                end = None
                kind = None
                while j < n:
                    c = L[j][0]
                    buf += c + "\n"
                    for ch in c:
                        if ch == "(":
                            paren += 1; started = True
                        elif ch == ")":
                            paren -= 1
                    if started and paren == 0:
                        tail = buf[buf.rfind(")") + 1:]
                        if "{" in tail:
                            kind = "def"; end = j; break
                        if ";" in tail:
                            kind = "decl"; end = j; break
                        if tail.strip() != "":
                            kind = "other"; end = j; break
                    j += 1
                    if j - i > 30:
                        break
                if kind in ("def", "decl"):
                    m = re.search(r"\b([A-Za-z_]\w*)\s*\(", buf)
                    name = m.group(1)
                    if name not in CTRL and not buf.lstrip().startswith("="):
                        res.append((i, end, name, kind, buf))
                    # skip body for defs
                    if kind == "def":
                        d = 0
                        k = i
                        seen = False
                        while k < n:
                            for ch in L[k][0]:
                                if ch == "{":
                                    d += 1; seen = True
                                elif ch == "}":
                                    d -= 1
                            if seen and d <= 0:
                                break
                            k += 1
                        i = k + 1
                        continue
                    i = end + 1
                    continue
        i += 1
    out = []
    for (s, e, name, kind, buf) in res:
        if want_defs and kind != "def":
            continue
        if (not want_defs) and kind != "decl":
            continue
        out.append((s, e, name, kind, buf))
    return L, out

def doc_above(L, s, e):
    # trailing comment on signature lines
    for k in range(s, e + 1):
        if L[k][2] and L[k][0].strip() != "":
            return True, L[k][3]
    k = s - 1
    if k >= 0 and L[k][1]:
        # collect block
        start = k
        while start - 1 >= 0 and L[start - 1][1]:
            start -= 1
        return True, "\n".join(L[x][3] for x in range(start, k + 1))
    return False, ""

def macros(path):
    text = open(path, encoding="utf-8").read()
    L = classify_lines(text)
    res = []
    base = os.path.basename(path)
    for idx, (code, conly, hasc, raw) in enumerate(L):
        m = re.match(r"^\s*#\s*define\s+([A-Za-z_]\w*)(\(?)(.*)$", code)
        if not m:
            continue
        name, paren = m.group(1), m.group(2)
        if paren == "(":
            continue  # function-like macro
        if re.match(r"^_?[A-Z0-9_]*_H_?$", name) and (name.endswith("_H") or name.endswith("_H_") or name.endswith("_INC")):
            continue
        # include guard: name equals file guard
        guard = base.upper().replace(".", "_")
        if name == guard or name == guard + "_":
            continue
        # documented?
        doc = False
        comment = ""
        if hasc:
            doc = True
            comment = raw
        else:
            # continuation lines
            k = idx
            while L[k][3].rstrip().endswith("\\") and k + 1 < len(L):
                k += 1
                if L[k][2]:
                    doc = True
                    comment = L[k][3]
        if not doc and idx > 0 and L[idx - 1][1]:
            doc = True
            s = idx - 1
            while s - 1 >= 0 and L[s - 1][1]:
                s -= 1
            comment = "\n".join(L[x][3] for x in range(s, idx))
        res.append((idx, name, doc, comment))
    return res

def comment_density(files):
    total = 0
    com = 0
    for f in files:
        L = classify_lines(open(f, encoding="utf-8").read())
        lines = L[:-1] if L and L[-1][3] == "" and open(f, encoding="utf-8").read().endswith("\n") else L
        for (code, conly, hasc, raw) in lines:
            total += 1
            if hasc:
                com += 1
    return com, total

def main(root, verbose=False):
    srcs = sorted(glob.glob(os.path.join(root, "src", "*.c")))
    hdrs = sorted(glob.glob(os.path.join(root, "include", "*.h")))
    report = {"func": [], "api": [], "macro": []}
    for f in srcs:
        L, fns = find_functions(f, True)
        for (s, e, name, kind, buf) in fns:
            ok, doc = doc_above(L, s, e)
            boiler = ok and any(b in doc for b in BOILER)
            report["func"].append({"file": os.path.relpath(f, root), "line": s + 1, "name": name,
                                   "static": "static" in buf.split("(")[0], "doc": ok, "boilerplate": boiler})
    for f in hdrs:
        L, fns = find_functions(f, False)
        for (s, e, name, kind, buf) in fns:
            ok, doc = doc_above(L, s, e)
            boiler = ok and any(b in doc for b in BOILER)
            report["api"].append({"file": os.path.relpath(f, root), "line": s + 1, "name": name, "doc": ok, "boilerplate": boiler})
    for f in hdrs + srcs:
        for (idx, name, doc, comment) in macros(f):
            report["macro"].append({"file": os.path.relpath(f, root), "line": idx + 1, "name": name, "doc": doc})
    summary = {}
    for k in ("func", "api", "macro"):
        tot = len(report[k])
        d = sum(1 for x in report[k] if x["doc"])
        b = sum(1 for x in report[k] if x.get("boilerplate"))
        summary[k] = {"total": tot, "documented": d, "undocumented": tot - d, "boilerplate": b,
                      "pct": round(100.0 * d / tot, 2) if tot else 100.0}
    st = [x for x in report["func"] if x["static"]]
    summary["func_static"] = {"total": len(st), "documented": sum(1 for x in st if x["doc"])}
    c, t = comment_density(srcs + hdrs)
    summary["comment_density"] = {"comment_lines": c, "total_lines": t, "pct": round(100.0 * c / t, 2)}
    print(json.dumps(summary, indent=1))
    if verbose:
        for k in ("func", "api", "macro"):
            for x in report[k]:
                if not x["doc"]:
                    print("MISSING", k, x["file"], x["line"], x["name"])
            for x in report[k]:
                if x.get("boilerplate"):
                    print("BOILER", k, x["file"], x["line"], x["name"])
    json.dump(report, open(os.path.join(os.getcwd(), "audit_" + os.path.basename(root.rstrip("/")) + ".json"), "w"), indent=1)
    ok = all(summary[k]["undocumented"] == 0 for k in ("func", "api", "macro"))
    return 0 if ok else 1

if __name__ == "__main__":
    root = sys.argv[1]
    verbose = "-v" in sys.argv
    sys.exit(main(root, verbose))
