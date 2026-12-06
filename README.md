# Kociemba Two-Phase Cube Solver

A Rubik's Cube solver for make.fun's "Build the best Rubik's Cube solver,
6 December 2026" bounty. One program answers all 10 cubes of a set in a
single run: `node main.ts` reads `/input/<id>/cube.txt` (54-letter facelet
string, Kociemba order) and writes `/output/<id>/solution.txt` (moves in the
half-turn metric), within one 60-second wall budget for the whole set.

## How it works

Kociemba's two-phase algorithm. Phase 1 drives the cube into the subgroup
G1 (oriented corners and edges, E-slice edges in their slice) using
breadth-first pruning tables over (corner twist, E-slice) and (edge flip,
E-slice); phase 2 finishes inside G1 with pruning tables over (corner
permutation, E-slice permutation) and (U/D edge permutation, E-slice
permutation). All tables are built at startup, so the repository ships only
source code.

The search is iterative deepening over the total length: it secures a
20-move solution first, then tries for 19 and for 18 within fixed node
budgets, falling back to 21/22 only when nothing shorter was found. Phase-1
moves are tried in order of increasing child lower bound at shallow depths.
Every budget is a node count — no clock reads, no randomness — so two runs
on the same set produce byte-identical output.

## Files

- `main.ts` — entry point: I/O driver.
- `solver.ts` — the solver: move definitions, coordinates, pruning tables,
  two-phase search.
- `LICENSE` — MIT.
