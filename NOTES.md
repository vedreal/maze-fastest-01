# Notes

## Scoring shape

Entries that pass every hidden test are ranked by least total CPU time, so
the goal is not one fast algorithm but the right algorithm per maze, with
cheap switching and bounded waste when a guess is wrong. The brief's own
measurements: plain BFS reference 1.75s total, bidirectional level BFS
1.62s, heap A* 3.07s, bitset BFS 0.97s on the 9 tests it finished but past
the 1.9s cap on the long-corridor test (its cost is path length x grid
size). Each test holds several mazes (about 320k cells total), mazes up to
400k cells, about a sixth with no path.

## Algorithms

### Bucket A* (heuristic dive)
With a consistent Manhattan heuristic, a neighbour's `f = g + h` is either
the parent's `f` (move towards E) or `f + 2` (move away), so two stacks
suffice instead of a heap: the current-`f` stack (LIFO, so equal-`f` cells
are explored depth-first, diving towards E) and the next-`f` stack. Away
moves are deferred: popped cells are remembered and their away neighbours
generated only when the current bucket empties, so a successful monotone
dive never pays for away pushes. Frontier entries pack cell index and the
signed row/column offsets to E into one int; a `best[]` list allows
rediscovery with a smaller `g` (first discovery in A* need not be optimal)
and stale entries are skipped on pop. Returning when E is first generated
is safe: its parent was popped in nondecreasing `f` order and the parent's
`f` equals the generated path length, so no frontier cell can lead to a
shorter path.

A* is only attempted when the sampled wall density (every 17th byte) is at
most 0.46, under a pop budget proportional to the estimated bitset cost
(`d` levels at a per-level cost linear in grid size), with a
density-dependent fraction. The budget extends (doubling, up to a cap) only
while `f` stays within a small delta of the Manhattan distance `d`: on
random-wall / room / looped mazes `f - d` stays in single digits for tens
of thousands of pops, while on serpentines and perfect mazes `f - d` is in
the thousands after a few thousand pops, and on wall-line / staircase
barriers the density is near zero but nonzero, which gets the smallest
budget. Exact-zero sampled density (open grid) gets the largest budget.
Aborting wastes at most the budget, then the fallback runs from scratch
(the grid is untouched by A*).

### Bidirectional level BFS
Flat padded `bytearray` (stride = width + 1, newline cells and pad rows are
walls, so no bounds checks and no row wrap), values open/wall/A-visited/
B-visited, expanding the smaller frontier one whole level at a time.
Correctness of meeting detection: `da + db` grows by one per expansion,
the visited sets first intersect exactly when `da + db` reaches the true
distance, and that intersection is always seen as a neighbour of the new
frontier, so the first meeting returns `da + db`. This is the workhorse
for perfect mazes and serpentines, where frontiers are a handful of cells
and bitset BFS would need tens of thousands of full-grid expansions.

### Bitset BFS
The grid is one Python int (built by translating the maze bytes to an
ASCII `0`/`1` string and calling `int(..., 2)`, both C loops); one level
is `((f<<1)|(f>>1)|(f<<stride)|(f>>stride)) & unvisited`. The newline
column is a zero bit, so shifts cannot wrap rows. Bit order is chosen so
the start sits at a low bit position (early frontiers are small ints), and
the target test uses `f & target_bit` or `(f >> epos) & 1`, whichever
touches fewer digits. Entry is from the bidirectional probe: if either
frontier exceeds a threshold proportional to grid size (where a bitset
level becomes cheaper than expanding that many cells in Python), the
visited positions tracked during the probe seed the bitset phase from that
side. At checkpoints, if the bitset frontier collapses to half the
threshold, the state converts back to bidirectional BFS (visited mask
overlaid onto the byte grid with `int.from_bytes`/`to_bytes`, frontier
positions extracted with `format(..., 'b')` + `find`), so a corridor after
an open area cannot stall it.

## Verification

- Fuzz vs an independent deque BFS reference: 5,112 cases (small random
  grids at densities 0-0.7 and all shapes including 1xN / Nx1; medium
  structured mazes - open, random, perfect, looped, serpentine, rooms,
  lattice, wall line - with S/E relocated at random), all matching.
- End-to-end I/O test through `/input/<id>.in` -> `/output/<id>.out` with
  edge mazes (1x2, 2x1, wrap traps, wall between S and E, 1x30 corridor).
- Simulated 10 hidden-test-like files (several deliberately larger than
  the brief's per-test cell cap): all answers correct, slowest single run
  about 0.35s locally, far under the 1.9s cap.

## Benchmarks (local, Python 3.12, min of 7, process time)

565x565-class mazes (~320k cells), solver only:

| maze | answer | time |
|---|---|---|
| open | 1128 | ~2 ms |
| sparse 2% walls | 1128 | ~5 ms |
| lattice pillars | 1128 | ~2 ms |
| random 12% / 20% walls | 1128 | ~15-23 ms |
| rooms with doors | 1128 | ~21 ms |
| looped perfect maze | ~1132 | ~43-117 ms |
| random 35% walls | ~1180 | ~68-94 ms |
| wall line with gap | 752 | ~54 ms |
| wall line, no path | -1 | ~45 ms |
| staircase, no path | -1 | ~32 ms |
| perfect maze | 19k-47k | ~47-87 ms |
| serpentine 400x800 | 106666 | ~140 ms |

For comparison on the same machine, plain bidirectional BFS takes
~190-310 ms on the open/sparse/lattice cases and bitset BFS alone takes
seconds on the perfect/serpentine cases. Local timings are noisy (shared
VM); the ratios, not the absolutes, drove the tuning.
