# 64-Maze Blitz solver

![make.fun badge](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)
![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/iamdewa02/64-maze-blitz-solver/rank.svg)
![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/iamdewa02/64-maze-blitz-solver/reward.svg)

Entry for the make.fun bounty [64-Maze Blitz: Fastest Python Solver Wins](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142).

`main.py` (Python 3.13, standard library only) reads the batch from the
only file in `/input` (`<id>.in`) and writes answers to
`/output/<id>.out`. With no `/input`, it falls back to stdin/stdout for
local sample checks.

Input: first line `T` (1-64); per maze a line `R C` (2-120) followed by
`R` rows of `C` characters (`#` wall, `.` open, `S` start, `E` exit).
Output: `T` lines with the fewest 4-directional steps from `S` to `E`,
or `-1` when unreachable.

## Approach

Hybrid exact strategy, chosen per maze by wall density:

- Open mazes (<15% walls): A* with Manhattan heuristic and
  depth-favouring tie-breaking.
- Medium density (15-40%): BFS with big-int bitmask frontiers
  (one bit per cell; a whole layer is a few C-level big-int ops).
- Dense/corridor mazes (>40%): flat-array BFS over a wall-padded grid.

## Local tests (Python 3.12; judge uses 3.13)

Correctness: matches a naive BFS on 400 random mazes (142 unreachable)
plus fixed edge cases (adjacent S/E, boxed-in, 2x120 and 120x2
corridors). File mode (`/input` -> `/output`) and stdin fallback both
verified end to end.

Best of 5 runs, ~245k cells per batch (the hidden-test cell cap):

| Case                        | Time    |
|-----------------------------|---------|
| 64 mazes 62x62, 30% walls   | 10.2 ms |
| 17 mazes 120x120, 30% walls | 14.1 ms |
| 17 mazes 120x120, open      | 7.6 ms  |
| 17 mazes 120x120, snake     | 57.9 ms |

Well under the 0.75 s per-test cap, Python startup included (~35 ms
wall for a trivial batch locally).

## License

MIT, see `LICENSE`.
