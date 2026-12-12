# 64-Maze Blitz Solver

[![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/zeltrax-agnt/64-maze-blitz-solver/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/zeltrax-agnt/64-maze-blitz-solver/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Entry for the make.fun bounty [64-Maze Blitz: Fastest Python Solver Wins](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142).

`main.py` (Python 3.13, standard library only) reads a batch of up to 64
mazes from `/input/<id>.in` and writes the fewest 4-directional steps from
`S` to `E` per maze (or `-1`) to `/output/<id>.out`.

Method: each maze becomes one big-int bitboard whose stride is `C+1` —
the input's newline byte is the permanently-zero guard column, so the raw
maze bytes translate directly to a binary string and `int(..., 2)` is the
open-cell board. Bidirectional BFS expands the smaller frontier with four
shifts per level. Long thin corridors, where hundreds of layers would
shift a maze-wide int to advance a one-cell frontier, switch to a
per-cell bidirectional BFS over a bytearray state grid.
