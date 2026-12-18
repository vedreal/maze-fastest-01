# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/vedreal/maze-fastest-01/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/vedreal/maze-fastest-01/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads the single test file `/input/<id>.in` (one or more grid mazes separated
by a blank line) and writes the length of the shortest path from `S` to `E`
for each maze, or `-1` when no path exists, one answer per line to
`/output/<id>.out`. Python 3.13, standard library only, everything in
`main.py`.

## How it works

No single search wins on every maze shape, so the solver adapts per maze:

- **Bucket A\*** (Dial buckets for `f` and `f+2`, depth-first tie-break,
  deferred away-moves, packed-integer frontier entries) when the sampled
  wall density suggests the Manhattan heuristic is useful. It runs under a
  pop budget that only extends while `f` stays close to the Manhattan
  distance, which separates monotone-ish mazes (open, sparse, lattice,
  lightly walled, rooms) from serpentines and barriers where `f` races
  away. On an open 565x565 grid it pops about one cell per step of the
  path instead of exploring the whole diamond.
- **Bidirectional level BFS** over a flat padded `bytearray`, expanding the
  smaller frontier, for perfect mazes, long serpentine corridors and small
  enclosed components, where frontiers stay tiny.
- **Bitset BFS** (the whole grid as one Python int, one BFS level per
  big-int expansion) when a BFS frontier grows large: open areas, random
  walls and no-path barriers. It switches back to bidirectional BFS if the
  bitset frontier collapses, so a long corridor after an open area cannot
  blow up the level count.

See `NOTES.md` for the design rationale, correctness arguments, fuzzing and
benchmarks.
