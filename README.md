# Rubik's Cube Solver — IDA* + pattern databases, three axes

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/akuraposo/rubiks-cube-solver-v4b/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/akuraposo/rubiks-cube-solver-v4b/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A from-scratch Rubik's Cube solver for the make.fun bounty **"Build the best
Rubik's Cube solver"**. One program (`main.ts`, Node 22, stdlib only) answers
all 10 cubes of a set in a single run, inside the 60-second wall budget,
deterministically: the search is cut off only by a fixed node budget, never by
the wall clock, so two runs write byte-identical solutions.

## Method

A Kociemba two-phase solver, written from scratch (cubie model, coordinates,
move tables and pruning tables are all built at startup from the cube
geometry — the repository ships only source code, ~41 KB):

- **Phase 1** drives the cube into the subgroup G1 = ⟨U, D, R2, L2, F2, B2⟩
  with IDA* over pruning tables built by BFS from the solved state
  (slice+twist, slice+flip, twist+flip; the heuristic is the max of the
  three). Phase-1 depths are enumerated **ascending**, so the cheap shallow
  depths find a good solution early and tighten the best-length cap before
  the expensive deep enumerations run.
- **Phase 2** solves inside G1 with IDA* over the two classic pruning tables
  (slice × corner-6-perm × parity, slice × edge-6-perm × parity), plus a
  **transposition table** that stores, per state, the largest "moves left" of
  a fully explored failed visit together with a verification key for the
  state — so a revisit with no more moves left is pruned soundly. Phase 2
  checks for a solved cube at every node. Phase 1 deliberately has **no**
  transposition table: its search is bounded by an absolute depth, so a visit
  with more moves left does not cover a visit with fewer, and pruning across
  depths there silently drops solutions.
- **Three axes.** The same search runs on the cube under three whole-cube
  orientations (the U/D, F/B and R/L axes as phase 1's axis), each with a
  third of the per-cube node budget, and the shortest solution is kept. A
  random scramble has no preferred axis, so the axis that happens to admit
  the shortest phase 1 wins.
- **Budget.** A fixed node budget for the whole set (480M nodes), with
  rollover: cubes (and orientations) that finish early hand their unused
  nodes to later ones. A plain two-phase fallback answers any cube the main
  search misses, so no cube is ever left without a solution. The program
  never reads the wall clock, the environment, or any randomness.

## Scores (kit scorer, local runs)

| Set | Score (of 1,000,000) | Avg moves | Lengths |
|---|---|---|---|
| Practice (kit) | **711,750** | 18.6 | 16 19 16 20 17 20 20 19 20 19 |
| Generated set A | **733,167** | 18.8 | 19 18 19 19 18 19 20 19 18 19 |
| Generated set B | **787,300** | 18.1 | 19 19 19 20 20 15 17 16 17 19 |
| Generated set C | **741,534** | 18.4 | 19 18 19 16 20 17 18 19 19 19 |
| Generated set D | **750,304** | 18.1 | 19 21 16 16 18 18 18 16 20 19 |
| s1 / s2 / s3 | **753,059 / 704,964 / 725,623** | 18.1 / 19.2 / 18.9 | — |
| **Mean over 8 sets** | **738,463** | **18.5** | — |
| House baseline (two-phase 1.0.0) | 564,967 | ~21–22 | — |

Every set passed=1 with all 10 cubes answered; two runs on practice write
byte-identical output (deterministic).

## What was tried (ablations, practice set)

- **Phase-1 depth order:** middle-out (11, 12, 10, 13, …) 671,983 →
  **ascending (0, 1, 2, …) 684,838** at the same 240M budget (+12,855).
- **Orientations:** 1 axis at 360M nodes 675,609 vs **3 axes 693,934**.
- **Full-perm phase-2 PDBs** (slice × full corner perm, slice × full UD-edge
  perm): dropped. (CP, slice) is isomorphic to (URF, slice, parity) — the
  corner permutation is fixed by the 6-corner coordinate plus parity — so
  they never beat the classic max on 20,000 random G1 states (0 wins) and
  the ablation scored identically (670,078, same lengths as without them).
- **Phase-2 move ordering by heuristic:** identical score (684,838); phase 2
  is ~1% of the nodes, so ordering changes nothing. Off.
- **Node budget (3 axes, ascending):** 240M → 684,838; 360M → 693,934;
  **480M → 711,750**; 600M → 711,750 (saturated: the extra nodes find
  nothing shorter on practice, so 480M is the sweet spot).
- **Build time:** the pruning-table BFS loops are fully inline (no
  per-transition closure), cutting table build from 5.7 s to 1.9 s of CPU
  and lifting throughput to ~15.3M nodes/s.

## How to run

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`MAKEFUN_DEBUG=1` prints per-cube lengths and node counts to stderr. The
solver reads only `/input/<id>/cube.txt` files and writes
`/output/<id>/solution.txt` files (one move string per cube, half-turn
metric), verifying each solution locally before writing it.
