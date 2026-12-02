# Build log

Solver: single-file `main.ts`, Kociemba two-phase search written from
scratch. Cubie move tables are derived at startup from 3D geometry
(cubie positions + layer rotations); phase-1 (twist/flip/UD-slice) and
phase-2 (corner/edge/slice permutation) pruning tables are built by
BFS at runtime. Each cube is searched in six frames (identity,
inverse, and two whole-cube rotations with their inverses) under one
deterministic node budget of 75,000,000 search nodes per cube, split
across frames with rollover. Phase-1 endpoints are bucketed by their
phase-2 lower bound and solved lowest-first; phase-2 search uses a
transposition table of failed states; candidate moves are ordered by
child heuristic in both phases. No wall clock is read anywhere, so
repeated runs are byte-identical. Every solution is verified by
replay on the cubie model before it is written; a verified quick
two-phase solution is the fallback.

## Practice set (kit practice/input, pars from practice/reference)

| instance | moves | par | points |
|----------|-------|-----|--------|
| i001 | 16 | 14 | 812.5 |
| i002 | 17 | 15 | 822.8 |
| i003 | 16 | 14 | 812.5 |
| i004 | 20 | 14 | 592.0 |
| i005 | 17 | 16 | 908.7 |
| i006 | 19 | 14 | 634.3 |
| i007 | 19 | 14 | 634.3 |
| i008 | 19 | 15 | 698.6 |
| i009 | 20 | 16 | 712.0 |
| i010 | 17 | 15 | 822.8 |

Practice score: **745,064** of 1,000,000 (kit `grade-local`, two
executions reproduced byte for byte). Solutions run 1–6 moves above
par (16–20 moves against pars of 14–16); no practice cube reached
par.

## Random scrambles

30 self-generated cubes (scramble lengths 16–18 HTM with no
cancelling neighbours, matching the kit generator's rule), every
solution replayed with the kit cube model:

- solved: 30/30
- moves − par: min +1, median +3, mean +3.07, max +5
- mean points per cube: 759.6

## Runtime and determinism

- 10-cube runtime: ~31 s locally for the practice set; the 60 s
  limit is budgeted by node count, not by clock.
- Determinism: two runs on the practice set produced byte-identical
  output files (`diff -r` clean).
- Edge cases: solved cube → empty solution; one-move scramble →
  its inverse; malformed input → empty (valid-format) solution.

## Verification performed during development

- Coordinate move tables checked against cubie-model move
  application on random states: 0 mismatches.
- Phase-2 solver checked against exact BFS distances in the
  phase-2 coordinate space (depth ≤ 7): optimal on all 300 sampled
  states, all solutions replay to solved.
- Phase-1 heuristic checked admissible against shortest phase-1
  solutions on random states.
