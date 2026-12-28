# Fifteen Flash Solver

A* optimal 15-puzzle solver using additive disjoint pattern databases for tile groups [1,2,5,6,9], [3,4,7,8,12], [10,11,13,14,15] stored in tables.txt, also read on the transposed board. The heuristic is admissible, so answers are provably the fewest moves.

Reads the only file in MAKEFUN_INPUT_DIR (fallback /input), holding 1-14 boards back to back (4 lines of 4 ints each), and writes one optimal-move integer per line to the same-stem .out file in MAKEFUN_OUTPUT_DIR (fallback /output).

[![make.fun](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)
[![rank](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/safwanyaagob200-wq/fifteen-flash-solver/rank.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)
[![reward](https://make.fun/badge/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012/safwanyaagob200-wq/fifteen-flash-solver/reward.svg)](https://make.fun/bounty/u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-sliding-15-puzzle-blitz-fastest-solver-15911012)
