# Rubik's Cube Solver

[![make.fun bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![make.fun rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/surya-palo/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![make.fun reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/surya-palo/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A two-phase Rubik's Cube solver written from scratch in a single
`main.ts` (Node 22, no dependencies). It reads each `/input/<id>/cube.txt`
facelet string and writes a short half-turn-metric solution to
`/output/<id>/solution.txt`.

The cubie model and move tables are derived at startup from 3D geometry
(cubie positions and layer rotations). Phase-1 coordinates
(twist/flip/UD-slice) and phase-2 coordinates (corner/edge/slice
permutations) get BFS pruning tables built at runtime. Each cube is
solved by enumerating phase-1 solutions in increasing length, solving
phase 2 optimally for each endpoint, and keeping the shortest total,
under a deterministic node budget (no wall-clock cutoffs, so repeated
runs are byte-identical). Every solution is verified by replay before
it is written.
