# Rubik's Cube Solver

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mietrea519-cyber/rubiks-cube-solver-01-run-20261129/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/mietrea519-cyber/rubiks-cube-solver-01-run-20261129/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

Built for the [rubiks-cube-solver-01-run-20261129](https://make.fun/c/rubiks-cube-solver-01-run-20261129) bounty on make.fun.

A solver for 3×3×3 Rubik's cubes, written from scratch: Herbert Kociemba's
two-phase algorithm, run as twelve independent searches per cube and keeping
the shortest solution found.

## How it works

The cube is modelled in cubie form (corner/edge permutation and orientation).
The move tables are not copied from anywhere: each facelet is a (position,
outward normal) pair on the integer lattice, a face turn is a −90° rotation
about that face's outward normal, and the six quarter-turn cubie moves are
read off by turning a solved cube and parsing the resulting facelet string.

**Phase 1** drives the cube into the subgroup H = ⟨U, D, R2, F2, L2, B2⟩
(corners and edges oriented, the four middle-layer edges in the middle
layer), by IDA* over exact pruning tables for (twist, slice) and
(flip, slice). **Phase 2** solves inside H, by IDA* over exact pruning
tables for (corner permutation, slice, parity) and (edge permutation, slice,
parity). All tables are built once at startup by breadth-first search, so
nothing is shipped but source.

Each cube is searched **twelve times** — the three choices of which pair of
faces is the U/D axis, on the cube and on its inverse, each plain and
mirrored — and the shortest solution wins. The searches are independent
draws from the same distribution, so the best of twelve is typically one to
three moves shorter than any single search.

## Determinism and budget

The program budgets by **node counts, never the wall clock**: each search
runs until it has spent its node budget (3,000,000 nodes by default) or has
proven it cannot do better. It reads no clock and no randomness, so two runs
on the same input produce byte-identical output. Ten cubes take about
15–20 seconds on one CPU, inside the 60-second wall budget.

## Running it

```sh
node main.ts   # reads /input/<id>/cube.txt, writes /output/<id>/solution.txt
```

`MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR` override the directories.
Node 22 or later, no dependencies, no network. `main.ts` is erasable
TypeScript; the solver itself is plain JavaScript in `solver.mjs`.

## Scoring

Each cube is a random 16–18 move scramble, scored against par (scramble
length − 2): 200 points for solving it, plus 800 × min(1, par/moves)². On
the kit's practice set this entry averages about 18.6 moves, for a score of
about 711,000 of 1,000,000 — against about 565,000 for the house baseline's
first two-phase solution (mean 21.8 moves).

## Files

- `main.ts` — entry point: reads the cubes, writes the solutions.
- `solver.mjs` — the cube model, the Kociemba coordinates and pruning
  tables, the two-phase search, and the twelve-search driver.
- `LICENSE` — MIT.
