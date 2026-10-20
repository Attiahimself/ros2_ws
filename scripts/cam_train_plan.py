#!/usr/bin/env python3
"""Recording plan for the camera-layout detector training data (A4), with the checks the owner asked for.
Parameters (Stage 2 levels, docs/thesis_yolo_training_2026-10-06.txt): SUV speed 0.3/0.5/0.8 m/s, SUV start x0
5/7/9 m, SUV lateral y0 0.55/0.80/1.05 m, ego speed 0.3/0.5/0.7 m/s. The A5 evaluation scenario (seeds 1-20: SUV 0.5
m/s, x0 9, y0 0.80, ego 0.5) is excluded from every split.
  train: 18 SUV recordings = two orthogonal arrays OA(9, 4, 3) (every pair of levels of every two parameters appears
         in each array) + 3 SUV-absent recordings (ego 0.30, 0.40, 0.70 m/s)
  val  : 3 SUV recordings, each level of each parameter exactly once + 1 SUV-absent (ego 0.45)
  test : 6 SUV recordings = two such Latin sets + 2 SUV-absent (ego 0.55, 0.65)
Checks: all SUV combinations distinct across ALL recordings (no combination repeats within or across splits), the A5
combination absent, val and each test set Latin, the train arrays orthogonal, SUV-absent ego speeds disjoint.
Search: deterministic (numpy default_rng(seed)), first valid assignment.
Usage: cam_train_plan.py <out_csv> [rng_seed]
"""
import csv, itertools, sys
import numpy as np

out = sys.argv[1]
rng = np.random.default_rng(int(sys.argv[2]) if len(sys.argv) > 2 else 0)
LV = {'suv_speed': (0.3, 0.5, 0.8), 'suv_x0': (5.0, 7.0, 9.0), 'suv_y0': (0.55, 0.80, 1.05), 'ego_speed': (0.3, 0.5, 0.7)}
P = list(LV)
A5 = (1, 2, 1, 1)  # level indices of (0.5, 9, 0.80, 0.5)
OA = [(i, j, (i + j) % 3, (i + 2 * j) % 3) for i in range(3) for j in range(3)]  # OA(9, 4, 3), strength 2


def permuted_oa():
    perms = [rng.permutation(3) for _ in P]
    cols = rng.permutation(4)
    return [tuple(perms[c][row[cols[c]]] for c in range(4)) for row in OA]


def latin():
    perms = [rng.permutation(3) for _ in P]
    return [tuple(perms[c][r] for c in range(4)) for r in range(3)]


def is_orth(rows):
    return all(len({(r[a], r[b]) for r in rows}) == 9 for a, b in itertools.combinations(range(4), 2))


for attempt in range(100000):
    tr = permuted_oa() + permuted_oa()
    va, t1, t2 = latin(), latin(), latin()
    allc = tr + va + t1 + t2
    if len(set(allc)) == len(allc) and A5 not in allc:
        break
else:
    sys.exit('no valid plan found')
rows = []
for split, combos in (('train', tr), ('val', va), ('test', t1 + t2)):
    for k, c in enumerate(combos):
        rows.append(dict(split=split, name=f'{split[:2]}{k + 1:02d}', mode='suv', **{p: LV[p][c[i]] for i, p in enumerate(P)}))
for split, speeds in (('train', (0.30, 0.40, 0.70)), ('val', (0.45,)), ('test', (0.55, 0.65))):
    for k, v in enumerate(speeds):
        rows.append(dict(split=split, name=f'{split[:2]}n{k + 1}', mode='nosuv', suv_speed='', suv_x0='', suv_y0='', ego_speed=v))
with open(out, 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=['split', 'name', 'mode'] + P); w.writeheader(); w.writerows(rows)
print(f'attempt {attempt}: plan written to {out}')
for r in rows:
    print(f"  {r['split']:5s} {r['name']:6s} {r['mode']:5s} " + ' '.join(f"{p} {r[p]}" for p in P))
print('CHECKS:')
print(f'  SUV recordings {len(allc)}, distinct combinations {len(set(allc))} -> repeats: {len(allc) - len(set(allc))}')
print(f'  A5 combination (0.5, 9, 0.80, 0.5) present: {A5 in allc}')
print(f'  train arrays orthogonal (all 54 two-parameter level pairs in each): {is_orth(tr[:9])}, {is_orth(tr[9:])}')
print(f'  val / test sets Latin (each level of each parameter once): ' +
      ', '.join(str(all(len({r[c] for r in s}) == 3 for c in range(4))) for s in (va, t1, t2)))
for p_i, p in enumerate(P):
    cnt = {sp: [sum(1 for c in cs if c[p_i] == l) for l in range(3)] for sp, cs in (('train', tr), ('val', va), ('test', t1 + t2))}
    print(f'  {p:9s} level counts {LV[p]}: ' + ', '.join(f'{sp} {v}' for sp, v in cnt.items()))
ns = {sp: [r['ego_speed'] for r in rows if r['mode'] == 'nosuv' and r['split'] == sp] for sp in ('train', 'val', 'test')}
print(f'  SUV-absent ego speeds {ns}; disjoint: {len(set(sum(ns.values(), []))) == len(sum(ns.values(), []))}')
