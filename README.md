# Kociemba Two-Phase Rubik's Cube Solver — 17.4 moves on average, 781,084 of 1,000,000 on the practice set

## Every cube solved, 10 of 10, in 41 seconds for the whole set — no dependencies, no network, fully deterministic

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/hiduplahzomb/rubiks-cube-solver-01-run-20261129-ka/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/hiduplahzomb/rubiks-cube-solver-01-run-20261129-ka/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard)

A from-scratch implementation of Kociemba's two-phase algorithm in a single
`main.ts` (Node 22, erasable TypeScript, zero dependencies, no network, no
clock reads). It reads each cube's 54-letter facelet string from
`$MAKEFUN_INPUT_DIR/<id>/cube.txt` and writes the move string to
`$MAKEFUN_OUTPUT_DIR/<id>/solution.txt`.

## How it works

- **Phase 1** (IDA\*) brings the cube into the subgroup G1 — all edges and
  corners oriented, middle-slice edges in the middle slice — using the
  coordinates twist (3^7), flip (2^11) and slice (12 choose 4).
- **Phase 2** (IDA\*) solves inside G1 using corner permutation (8!),
  UD-edge permutation (8!) and middle-slice permutation (4!).
- **Pruning tables** are built at start-up by breadth-first search:
  combined tables twist+flip, slice+twist, slice+flip for phase 1, and
  corner+slice, edge+slice for phase 2.
- **Three axes**: the search is run with each of the U/D, R/L and F/B axes
  playing the role of U/D (via a whole-cube relabelling), and the shortest
  of the three solutions is kept.
- **Inverse viewpoint**: every cube is also solved from its inverse
  (inverting that solution solves the original). The inverse's phase-1
  search explores a genuinely different tree — different first-found
  paths and phase-2 endpoints — and finds shorter solutions the forward
  search cannot reach (i002 19 → 17, i007 20 → 19, i010 19 → 17). It runs
  only when the forward best is 18 or worse, so cubes already at 16–17
  pay nothing for it.
- **Pass 2 (depth-13 improvement), per-cube allocation**: pass 1 (phase-1
  depth ≤ 12) is saturated — its node budget is never exhausted — so the
  remaining time goes to one more phase-1 search at depth exactly 13
  (a single DFS, no re-enumeration of depths ≤ 12), trying phase 2 only
  at those depth-13 G1 states and keeping only improvements. Each cube
  still at 19 or worse gets its own 10.5M-node budget (3.5M per axis,
  forward axes first) inside a 55M global cap, so no cube can starve the
  ones after it — the old first-come-first-served cap left the last four
  cubes with no pass 2 at all. The 3.5M per-axis budget is sized from
  measurement: the pass-2 improvements that matter all appear within the
  first ~3.5M nodes (i004 21 → 15 at 1.1M, i006 20 → 19 at 2.9M, i009
  20 → 19 at 2.1M). The phase-1 searches prune each child in the parent
  loop (inlined heuristic), so the node budget counts only states that
  actually expand; replaying a phase-1 path for phase 2 applies
  precomputed per-move cp/ep permutations directly.
- **Deterministic**: all work is capped by fixed node budgets, never by
  the wall clock, so two runs write byte-identical output.

## Measured results

Practice set (`practice/` in the kit), scored with the kit's own scorer:

| cube | par | moves | points |
|------|-----|-------|--------|
| i001 | 14 | 16 | 812.5 |
| i002 | 15 | 17 | 822.8 |
| i003 | 14 | 16 | 812.5 |
| i004 | 14 | 15 | 896.9 |
| i005 | 16 | 17 | 908.7 |
| i006 | 14 | 19 | 634.3 |
| i007 | 14 | 19 | 634.3 |
| i008 | 15 | 19 | 698.6 |
| i009 | 16 | 19 | 767.3 |
| i010 | 15 | 17 | 822.8 |

- **Average solution length: 17.4 moves** (par averages 14.7)
- **Score: 781,084 of 1,000,000**, all 10 cubes answered and solved
- **Runtime: ~41 s** for the whole set of 10 (limit 60 s)
- **Determinism**: two runs on the practice set produce byte-identical
  `solution.txt` files
- **Fresh scrambles**: 12 self-generated 16–18-move scrambles, all solved,
  average 16.8 moves (first 10 score 848,702 with the kit's scorer)
- **House baseline, measured**: the kit's own two-phase 1.0.0 scores
  564,967 on the same practice set (21.7 moves on average, 1.8 s) — this
  entry beats it by 216,117 points

## Run it

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## License

MIT — see `LICENSE`.
