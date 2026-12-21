#!/usr/bin/env python3
"""Generate predict_covariance_blocks.h from PX4's SymForce output and check the structure the kernel relies on.

Reads python/ekf_derivation/generated/predict_covariance.h and fails unless:

  * F (the error-state transition) differs from the identity only in rows 0..8, read off _res(i, 23) (column 23 is
    terrain, whose F row is the identity), with all non-zeros in columns 0..14;
  * every other P-dependent temp, and every _res(i, j) with i <= 8 < j or 6 <= j <= 8, is
        A(i, j)                     = sum_k F(i, k) * P(k, j)        (SymForce's order)
        A(i, j) + A(i, j - 3) * dt  (j = 6..8)
    with the same expression text;
  * every _res(i, j) with 9 <= i <= j is P(i, j).

The 21 entries of the 6x6 rotation/velocity block and the coefficient temps they need are emitted verbatim, with the
A temps renamed, so their term order (and rounding) is SymForce's.

It also checks that covariance.cpp beside it is upstream's covariance.cpp with only the include and the call changed.

usage: extract_blocks.py <predict_covariance.h> <predict_covariance_blocks.h>
"""
import os
import re
import sys


def check(ok, what):
    if not ok:
        sys.exit(f"extract_blocks.py: {what}")


src_path, out_path = sys.argv[1], sys.argv[2]
text = open(src_path).read()
N = 24
LAST = N - 1

# ---- covariance.cpp beside this script = upstream's with the include and the call replaced ---------------------------
here = os.path.dirname(os.path.abspath(__file__))
upstream_cpp = os.path.join(os.path.dirname(src_path), "..", "..", "..", "covariance.cpp")
copy = open(os.path.join(here, "covariance.cpp")).read()
REPLACED = [
    ("#include <ekf_derivation/generated/predict_covariance.h>\n",
     "// adsbee: upstream's file with sym::PredictCovariance replaced by the same computation done in place.\n"
     '#include "predict_covariance_in_place.h"\n'),
    ("\tP = sym::PredictCovariance(_state.vector(), P,\n"
     "\t\t\t\t   imu_delayed.delta_vel / imu_delayed.delta_vel_dt, accel_var,\n"
     "\t\t\t\t   imu_delayed.delta_ang / imu_delayed.delta_ang_dt, gyro_var,\n"
     "\t\t\t\t   dt);\n",
     "\tadsbee_cov::PredictCovarianceInPlace(_state.vector(), P,\n"
     "\t\t\t\t\t     imu_delayed.delta_vel / imu_delayed.delta_vel_dt, accel_var,\n"
     "\t\t\t\t\t     gyro_var, dt);\n"),
]
for up, ours in REPLACED:
    check(copy.count(ours) == 1, "covariance.cpp: replaced lines not found")
    copy = copy.replace(ours, up)
check(copy == open(upstream_cpp).read(), "covariance.cpp differs from upstream's beyond the include and the call")

# ---- parse statements --------------------------------------------------------------------------------------------
temps = {}   # name -> expr (whitespace-normalized)
order = []
for m in re.finditer(r"const Scalar (_tmp\d+) =\s*(.*?);", text, re.S):
    temps[m.group(1)] = " ".join(m.group(2).split())
    order.append(m.group(1))
res = {}
for m in re.finditer(r"_res\((\d+), (\d+)\) =\s*(.*?);", text, re.S):
    res[(int(m.group(1)), int(m.group(2)))] = " ".join(m.group(3).split())
check(len(res) == N * (N + 1) // 2, len(res))


def uses_p(expr):
    if "P(" in expr:
        return True
    return any(uses_p(temps[t]) for t in re.findall(r"_tmp\d+", expr))


# ---- F rows from column 23 ----------------------------------------------------------------------------------------
TERM = re.compile(r"^([+-]?)\s*P\((\d+), (\d+)\)(?: \* (\w+))?$")


def split_terms(expr):
    """Split a flat sum 'a - b + c' into signed terms (no parentheses allowed)."""
    out, depth, cur = [], 0, ""
    for ch in expr:
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
        if depth == 0 and ch in "+-" and cur.strip():
            out.append(cur.strip())
            cur = ch
        else:
            cur += ch
    out.append(cur.strip())
    return out


def frow_of(expr, col):
    """[(k, sign, coef or None)] if expr is sum_k +-P(k, col) [* coef], else None."""
    terms = []
    for t in split_terms(expr):
        t = t.replace("+ ", "+").replace("- ", "-")
        m = TERM.match(t)
        if not m or int(m.group(3)) != col:
            return None
        terms.append((int(m.group(2)), m.group(1) or "+", m.group(4)))
    return terms


F = {}
for i in range(N):
    e = res[(i, LAST)]
    if i < 9:
        F[i] = frow_of(e, LAST)
        check(F[i] is not None, (i, e))
    else:
        check(e == f"P({i}, {LAST})", (i, e))
# F row i (i < 9) must have the self term with coefficient: rows 0..2 _tmp18 (|q|^2), 3..8 a plain +P(i, j)
for i in range(9):
    ks = [k for k, _, _ in F[i]]
    check(i in ks, (i, F[i]))
    check(all(k < 15 for k in ks), (i, F[i]))


def a_text(i, col):
    return " ".join(
        (("" if n == 0 and s == "+" else s + " ") + f"P({k}, {col})" + (f" * {c}" if c else ""))
        for n, (k, s, c) in enumerate(F[i])
    )


def match_a(expr):
    """(i, col) if expr is exactly SymForce's text of A(i, col)."""
    m = re.search(r"P\(\d+, (\d+)\)", expr)
    if not m:
        return None
    col = int(m.group(1))
    for i in range(9):
        if expr == a_text(i, col):
            return (i, col)
    return None


# ---- check every output outside the 6x6 block ------------------------------------------------------------------------
a_temps = {}
for t in order:
    if uses_p(temps[t]):
        a = match_a(temps[t])
        check(a is not None, f"P-dependent temp {t} is not an A(i, j): {temps[t]}")
        a_temps[t] = a


def a_of(token):
    """A index of a temp name or of an inline A expression."""
    if token in a_temps:
        return a_temps[token]
    return match_a(token)


for (i, j), e in res.items():
    if i >= 9:
        check(e == f"P({i}, {j})", ((i, j), e))
    elif j >= 9:
        a = a_of(e)
        check(a == (i, j), ((i, j), e))
    elif j >= 6:
        # A(i, j) + A(i, j-3) * dt, as 'A_text(i,j) + X * dt' or 'A_text(i,j) + dt * (A_text(i,j-3))'
        head = a_text(i, j)
        check(e.startswith(head + " + "), ((i, j), e))
        tail = e[len(head) + 3:]
        m1 = re.fullmatch(r"(_tmp\d+) \* dt", tail)
        m2 = re.fullmatch(r"dt \* \((.*)\)", tail)
        got = a_of(m1.group(1)) if m1 else (a_of(m2.group(1)) if m2 else None)
        check(got == (i, j - 3), ((i, j), e))
        # both spellings compute A(i, j) + A(i, j - 3) * dt (multiplication commutes)
    else:
        check(i <= j <= 5, (i, j))

# ---- emit the 6x6 block with renamed A temps -------------------------------------------------------------------------
need = set()


def rename(expr):
    # inline parenthesized A expressions first
    def repl_paren(m):
        a = match_a(m.group(1))
        if a is None:
            return m.group(0)
        return f"COV_HAND_A{a[0]}({a[1]})"
    prev = None
    while prev != expr:
        prev = expr
        expr = re.sub(r"\(((?:[^()]|P\(\d+, \d+\))*)\)", repl_paren, expr)

    def repl_tmp(m):
        t = m.group(0)
        if t in a_temps:
            i, j = a_temps[t]
            return f"COV_HAND_A{i}({j})"
        need.add(t)
        return t
    expr = re.sub(r"_tmp\d+", repl_tmp, expr)
    check("P(" not in expr, expr)
    return expr


block = {}
for i in range(6):
    for j in range(i, 6):
        block[(i, j)] = rename(res[(i, j)])
for i in range(9):
    for k, s, c in F[i]:
        if c and c.startswith("_tmp"):
            need.add(c)

# transitive closure of coefficient temps, in SymForce's order
closure = set()
stack = list(need)
while stack:
    t = stack.pop()
    if t in closure:
        continue
    closure.add(t)
    check(not uses_p(temps[t]), t)
    stack += re.findall(r"_tmp\d+", temps[t])

L = []
L.append("// Generated by extract_blocks.py from PX4's python/ekf_derivation/generated/predict_covariance.h")
L.append("// (SymForce, PX4-Autopilot, BSD-3-Clause: see ../LICENSE). Do not edit: re-run the script.")
L.append("// Included inside PredictCovarianceInPlace (predict_covariance_in_place.h).")
L.append("")
L.append("// Coefficient temps (no P): SymForce's names, expressions and order.")
for t in order:
    if t in closure:
        L.append(f"const Scalar {t} = {temps[t]};")
L.append("")
L.append("// F rows 0..8 (error-state transition, SymForce's term order): COV_HAND_FROW_i(P, c) = A(i, c).")
for i in range(9):
    parts = []
    for n, (k, s, c) in enumerate(F[i]):
        term = f"P({k}, c)" + (f" * {c}" if c else "")
        parts.append(("" if n == 0 and s == "+" else f"{s} ") + term)
    L.append(f"#define COV_HAND_FROW_{i}(P, c) ({' '.join(parts)})")
L.append("")
L.append("// 6x6 attitude/velocity block of F P F^T + Q: SymForce's expressions, A(i, m) = (F P)(i, m).")
L.append("#define COV_HAND_BLOCK66(R) \\")
items = []
for (i, j), e in sorted(block.items(), key=lambda kv: (kv[0][1], kv[0][0])):
    items.append(f"  R({i}, {j}) = {e};")
L.append(" \\\n".join(items))
open(out_path, "w").write("\n".join(L) + "\n")
print(f"ok: F rows 0..8 terms {[len(F[i]) for i in range(9)]}, A temps {len(a_temps)}, "
      f"coef temps {len(closure)}, block 6x6 {len(block)} entries -> {out_path}")
