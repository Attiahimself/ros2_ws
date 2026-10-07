#!/usr/bin/env python3
"""Stage 4: masking precision / recall from stage4_masks.py output, against the ORACLE-B truth (SUV footprint
grown by 0.15 m, true poses). Plain Python (csv only).
Per mask (detector @ threshold, and ORACLE-A):
  precision        = correctly masked / masked              (wrong = masked returns that are not SUV)
  recall (all)     = correctly masked / all SUV returns     (bounded by camera coverage, see drift report C3)
  recall (in view) = correctly masked / SUV returns inside the camera view (x_c > 0, 0 <= u <= width-1)
Split by: test (x1-x3, xn1) and test_baseline (s1-s5, n1-n5); SUV lateral position y0 (test: x3 0.55, x1 0.80,
x2 1.05; test_baseline all 0.80); SUV range at the scan (camera to SUV centre) 0-4 / 4-7 / 7-10 / > 10 m
(the LiDAR reaches 10 m). Every scan with a wrongly masked return is listed.
Usage: stage4_mask_report.py <masks_dir>
"""
import csv, os, sys

root = sys.argv[1]
TEST = ['x1', 'x2', 'x3', 'xn1']
BASE = ['s1', 's2', 's3', 's4', 's5', 'n1', 'n2', 'n3', 'n4', 'n5']
rows = {r: list(csv.DictReader(open(os.path.join(root, r, 'per_scan.csv')))) for r in TEST + BASE}
keys = [k[:-len(':masked')] for k in rows['x1'][0] if k.endswith(':masked')]
keys = keys[-1:] + keys[:-1]  # ORACLE-A first


def agg(sel, k):
    m = sum(int(r[f'{k}:masked']) for r in sel); c = sum(int(r[f'{k}:correct']) for r in sel)
    t = sum(int(r['truth']) for r in sel); v = sum(int(r['truth_in_view']) for r in sel)
    return m, c, m - c, t, v


def fmt(m, c, w, t, v):
    p = f'{100 * c / m:7.2f}%' if m else '     n/a'
    return f'{m:5d} {c:5d} {w:4d} {p} {100 * c / t if t else float("nan"):7.2f}% {100 * c / v if v else float("nan"):7.2f}%'


hdr = f'{"mask":28s} | {"masked":>5s} {"corr":>5s} {"wrong":>4s} {"precis.":>8s} {"rec all":>8s} {"rec view":>8s}'
for name, runs in (('TEST (x1-x3, xn1)', TEST), ('TEST_BASELINE (s1-s5, n1-n5)', BASE)):
    sel = [r for k in runs for r in rows[k]]
    _, _, _, t, v = agg(sel, keys[0])
    print(f'\n{"=" * 100}\n{name}: {len(sel)} scans; SUV returns (ORACLE-B truth) {t}, of them in the camera view {v} '
          f'({100 * v / t:.1f}%)')
    print(hdr)
    for k in keys:
        print(f'{k:28s} | {fmt(*agg(sel, k))}')
    print(f'\n{name}: by SUV range at the scan (scans with SUV returns only)')
    for lo, hi in ((0, 4), (4, 7), (7, 10), (10, 99)):
        s2 = [r for r in sel if r['suv_range'] not in ('', 'nan') and lo <= float(r['suv_range']) < hi]
        _, _, _, t2, v2 = agg(s2, keys[0])
        print(f'  range {lo}-{hi if hi < 99 else ">"} m: {len(s2)} scans, SUV returns {t2}, in view {v2}')
        for k in keys:
            print(f'     {k:28s} | {fmt(*agg(s2, k))}')
    if runs is TEST:
        print(f'\n{name}: by SUV lateral position y0 (one recording each)')
        for run, y in (('x3', 0.55), ('x1', 0.80), ('x2', 1.05)):
            s2 = rows[run]
            _, _, _, t2, v2 = agg(s2, keys[0])
            print(f'  y0 {y:.2f} ({run}): SUV returns {t2}, in view {v2}')
            for k in keys:
                print(f'     {k:28s} | {fmt(*agg(s2, k))}')
    print(f'\n{name}: every scan with a WRONGLY masked return (mask: wrong / masked)')
    n = 0
    for k_run in runs:
        for r in rows[k_run]:
            bad = [(k, int(r[f'{k}:wrong']), int(r[f'{k}:masked'])) for k in keys if int(r[f'{k}:wrong'])]
            if bad:
                n += 1
                print(f'  {k_run} scan {r["scan"]:>4s} t {r["stamp"]:>7s} SUV range {r["suv_range"]:>7s} m y0 {r["suv_y0"]}: '
                      + ', '.join(f'{k} {w}/{m}' for k, w, m in bad))
    print(f'  ({n} scans)')
