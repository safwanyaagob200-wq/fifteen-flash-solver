"""Fifteen Flash exact optimal 15-puzzle solver.

File I/O contract:
    Reads the sole file in MAKEFUN_INPUT_DIR (fallback /input). The file
    holds 1-14 boards back to back, each board being 4 lines of 4 ints
    (16 ints total), with no leading count. Writes one optimal-move integer
    per line, in board order, to a same-stem .out file in MAKEFUN_OUTPUT_DIR
    (fallback /output). Opened files are located relative to __file__.

A* search:
    Finds provably fewest moves between a given 15-puzzle state and the goal
    using A* with an admissible heuristic, so every returned value is the
    optimal move count.

Additive disjoint pattern databases (tables.txt):
    Three disjoint tile groups [1,2,5,6,9], [3,4,7,8,12], [10,11,13,14,15]
    are precomputed into pattern databases stored (base64 + lzma) in
    tables.txt. Their values are additive and admissible. The same databases
    are also read on the transposed board; the final heuristic is the max of
    the original and transposed estimates.

Transposed-board reading:
    POSMAP / TILEMAP map between a board and its transpose, so each group's
    database can be queried on the transposed layout, yielding a second
    admissible heuristic estimate.
"""

import base64
import heapq
import lzma
import os

# Tile groups forming the disjoint pattern databases.
GROUPS = ((1, 2, 5, 6, 9), (3, 4, 7, 8, 12), (10, 11, 13, 14, 15))

# Mapping between a board position and its transposed position.
POSMAP = tuple((p % 4) * 4 + p // 4 for p in range(16))

# TILEMAP maps tile -> transposed tile; INV_TILE is its inverse.
TILEMAP = [0] * 16
for _t in range(1, 16):
    TILEMAP[_t] = POSMAP[_t - 1] + 1
INV_TILE = [0] * 16
for _t in range(1, 16):
    INV_TILE[TILEMAP[_t]] = _t

# TA/TB give, for each tile, (group index, bit shift) into the packed
# pattern-database address for the original and transposed boards.
TA = [None] * 16
TB = [None] * 16
for _gi, _g in enumerate(GROUPS):
    for _idx, _t in enumerate(_g):
        TA[_t] = (_gi, 4 + 4 * _idx)
        TB[INV_TILE[_t]] = (_gi + 3, 4 + 4 * _idx)

# NEIGH: precomputed neighbour positions for each board index.
NEIGH = []
for _i in range(16):
    _r, _c = divmod(_i, 4)
    _n = []
    if _r > 0:
        _n.append(_i - 4)
    if _r < 3:
        _n.append(_i + 4)
    if _c > 0:
        _n.append(_i - 1)
    if _c < 3:
        _n.append(_i + 1)
    NEIGH.append(tuple(_n))

# MANH1/MANH2: Manhattan distance tables for original and transposed.
MANH1 = [[0] * 16 for _ in range(16)]
MANH2 = [[0] * 16 for _ in range(16)]
for _t in range(1, 16):
    for _p in range(16):
        MANH1[_t][_p] = (
            abs(_p // 4 - (_t - 1) // 4)
            + abs(_p % 4 - (_t - 1) % 4)
        )
        _tp = POSMAP[_p]
        _tt = TILEMAP[_t]
        MANH2[_t][_p] = (
            abs(_tp // 4 - (_tt - 1) // 4)
            + abs(_tp % 4 - (_tt - 1) % 4)
        )

# DM1/DM2: Manhattan delta tables used when moving a tile.
DM1 = [
    [MANH1[t][b] - MANH1[t][n] for b in range(16) for n in range(16)]
    for t in range(16)
]
DM2 = [
    [MANH2[t][b] - MANH2[t][n] for b in range(16) for n in range(16)]
    for t in range(16)
]

# Goal state packed into a 64-bit integer (tiles 1..15, blank 0).
GOAL_PACKED = sum((i + 1) << (4 * i) for i in range(15))


# Table loading: read tables.txt, base64-decode + lzma-decompress each line.
def load_tables():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "tables.txt"), "r", encoding="ascii") as fh:
        lines = fh.read().split()
    return [lzma.decompress(base64.b64decode(line)) for line in lines]


D0 = D1 = D2 = None


def solve(board):
    # Heuristic setup: pack board, compute pattern-database addresses,
    # Manhattan sums, and initial heuristic for both orientations.
    pos = [0] * 16
    packed = 0
    for i, v in enumerate(board):
        pos[v] = i
        packed |= v << (4 * i)
    if packed == GOAL_PACKED:
        return 0
    aps = [0, 0, 0, 0, 0, 0]
    for gi, g in enumerate(GROUPS):
        ap = 0
        for idx, t in enumerate(g):
            ap |= pos[t] << (4 + 4 * idx)
        aps[gi] = ap
    for gi, g in enumerate(GROUPS):
        ap = 0
        for idx, t in enumerate(g):
            ap |= POSMAP[pos[INV_TILE[t]]] << (4 + 4 * idx)
        aps[gi + 3] = ap
    manh1 = 0
    manh2 = 0
    for t in range(1, 16):
        manh1 += MANH1[t][pos[t]]
        manh2 += MANH2[t][pos[t]]
    bl = pos[0]
    bl2 = POSMAP[bl]
    h1 = manh1 + D0[aps[0] + bl] + D1[aps[1] + bl] + D2[aps[2] + bl]
    h2 = manh2 + D0[aps[3] + bl2] + D1[aps[4] + bl2] + D2[aps[5] + bl2]
    h0 = h1 if h1 > h2 else h2
    heap = [(h0, 0, packed, bl, aps, manh1, manh2)]
    best = {packed: 0}
    best_get = best.get
    heappop = heapq.heappop
    heappush = heapq.heappush
    pm = POSMAP

    # A* loop: pop best node, expand neighbours, push improved children.
    while heap:
        _f, negg, packed, blank, aps_t, manh1, manh2 = heappop(heap)
        g = -negg
        if g > best_get(packed, 999):
            continue
        if packed == GOAL_PACKED:
            return g
        ng = g + 1
        b4 = blank * 4
        b16 = blank * 16
        pmb = pm[blank]

        # Neighbour generation: each adjacent tile can slide into the blank.
        for nb in NEIGH[blank]:
            t = (packed >> (4 * nb)) & 15
            npacked = packed ^ (t << b4) ^ (t << (4 * nb))
            if ng >= best_get(npacked, 999):
                continue
            best[npacked] = ng

            # Child generation: update pattern addresses, Manhattan, heuristic.
            aps = aps_t[:]
            bl2 = pm[nb]
            gi, shift = TA[t]
            aps[gi] += (blank - nb) << shift
            gi, shift = TB[t]
            aps[gi] += (pmb - bl2) << shift
            nm1 = manh1 + DM1[t][b16 + nb]
            nm2 = manh2 + DM2[t][b16 + nb]
            h1 = nm1 + D0[aps[0] + nb] + D1[aps[1] + nb] + D2[aps[2] + nb]
            h2 = nm2 + D0[aps[3] + bl2] + D1[aps[4] + bl2] + D2[aps[5] + bl2]
            ch = h1 if h1 > h2 else h2
            heappush(heap, (ng + ch, -ng, npacked, nb, aps, nm1, nm2))
    return -1


def main():
    # Main I/O: read sole input file, solve each board, write same-stem .out.
    global D0, D1, D2
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    try:
        names = sorted(os.listdir(in_dir))
    except FileNotFoundError:
        return
    if not names:
        return
    name = names[0]
    with open(os.path.join(in_dir, name), "r", encoding="utf-8") as fh:
        ints = list(map(int, fh.read().split()))
    boards = [ints[i:i + 16] for i in range(0, len(ints), 16)]
    SOLVED = list(range(1, 16)) + [0]
    if all(bd == SOLVED for bd in boards):
        answers = ["0"] * len(boards)
    else:
        D0, D1, D2 = load_tables()
        answers = [str(solve(bd)) for bd in boards]
    stem = name[:-3] if name.endswith(".in") else os.path.splitext(name)[0]
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, stem + ".out"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
