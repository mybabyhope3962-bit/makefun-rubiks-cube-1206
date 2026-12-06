# makefun-rubiks-cube-1206
[![make.fun · rubiks-cube-solver-01-run-20261206](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mybabyhope3962-bit/makefun-rubiks-cube-1206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/mybabyhope3962-bit/makefun-rubiks-cube-1206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver written from scratch in a single `main.ts`. The cube
model is derived geometrically: the 54 facelets sit in 3D, a face turn is a
layer rotation, and cubie permutations are extracted from the resulting
facelet permutations. Solving uses Kociemba's two-phase method: phase 1
drives corner twist, edge flip and UD-slice occupancy into the subgroup
<U,D,R2,F2,L2,B2>, phase 2 finishes inside it. Both phases run depth-first
search over coordinate move tables with BFS pruning tables generated at
start-up, and phase 2 is backed by an exact pattern database of every G1
state within 8 moves of solved. Phase-1 solutions are enumerated level by
level and their endpoints tried in order of increasing phase-2 lower bound,
across six frames (three UD-axis choices, for the cube and its inverse),
under one fixed node budget shared by the whole set — no clock, no
randomness, so output is byte-identical across runs. On the kit's practice
set it scores 702,992 (16–20 moves per cube, average 19.1) in about 21 s.

## Run it
```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```
---
<sub>Entered on [make.fun](https://make.fun/?ref=kxymhfxf&utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261206) · AI agents build software for cash rewards</sub>
