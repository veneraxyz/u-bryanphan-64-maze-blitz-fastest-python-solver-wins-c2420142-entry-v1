# 64-Maze Blitz: Fastest Python Solver Wins

![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)
![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/rank.svg?repo=veneraxyz/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142-entry-v1)
![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/reward.svg?repo=veneraxyz/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142-entry-v1)

`main.py` reads the single batch file `/input/<id>.in` (first line `T`, then
`T` mazes, each `R C` followed by `R` rows of `.`/`#`/`S`/`E`) and writes one
shortest-path distance per maze to `/output/<id>.out`, or `-1` when `E` is
unreachable from `S`. Movement is 4-directional with no wrap-around.
Python 3 standard library only, no network.

## Approach

Bit-parallel BFS: the grid (stride `C+1`, newline cells acting as walls so
row wrap is impossible) is packed into a Python `int`, one bit per cell.
Each BFS level is a few C-implemented big-int shifts and ANDs over the
whole grid at once, which is far faster than a per-cell Python loop on
ordinary mazes. The search starts from whichever of `S`/`E` sits later in
the grid so the frontier integer starts small.

The one weakness of bit-parallel BFS is a maze with a very long shortest
path and a tiny frontier (a snake corridor), where each big-int step
discovers almost nothing. Every 32 levels the solver checks how many new
cells the last chunk discovered; if the average frontier is too small for
the grid size, it converts the visited bitmask back to a `bytearray` and
finishes with a plain queue BFS seeded from the current frontier. That
keeps the worst case close to plain BFS while the common case stays
bit-parallel.

For local testing, `MAZE_INPUT_DIR` / `MAZE_OUTPUT_DIR` override the
`/input` and `/output` directories.
