#!/usr/bin/env python3
"""Optimal 15-puzzle solver."""

import sys
import heapq
from collections import deque

GOAL = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0)
GOAL_BYTES = bytes(GOAL)

GOAL_POS = [0] * 16
for i, v in enumerate(GOAL):
    GOAL_POS[v] = i

NEIGH = []
for i in range(16):
    n = []
    r, c = divmod(i, 4)
    if r > 0: n.append(i - 4)
    if r < 3: n.append(i + 4)
    if c > 0: n.append(i - 1)
    if c < 3: n.append(i + 1)
    NEIGH.append(n)

MAN = [[0] * 16 for _ in range(16)]
for v in range(16):
    for i in range(16):
        MAN[v][i] = abs(i // 4 - GOAL_POS[v] // 4) + abs(i % 4 - GOAL_POS[v] % 4)


def manhattan_bytes(sb):
    s = 0
    for i in range(16):
        v = sb[i]
        if v:
            s += MAN[v][i]
    return s


def linear_conflict_bytes(sb):
    add = 0
    for r in range(4):
        base = r * 4
        tiles = []
        for c in range(4):
            v = sb[base + c]
            if v and (GOAL_POS[v] >> 2) == r:
                tiles.append((v, c))
        L = len(tiles)
        for a in range(L):
            va, ca = tiles[a]
            gpa = GOAL_POS[va] & 3
            for b in range(a + 1, L):
                vb, cb = tiles[b]
                if (gpa < (GOAL_POS[vb] & 3)) != (ca < cb):
                    add += 2
    for c in range(4):
        tiles = []
        for r in range(4):
            v = sb[r * 4 + c]
            if v and (GOAL_POS[v] & 3) == c:
                tiles.append((v, r))
        L = len(tiles)
        for a in range(L):
            va, ra = tiles[a]
            gpa = GOAL_POS[va] >> 2
            for b in range(a + 1, L):
                vb, rb = tiles[b]
                if (gpa < (GOAL_POS[vb] >> 2)) != (ra < rb):
                    add += 2
    return add


def bfs_table(depth):
    table = {GOAL_BYTES: 0}
    q = deque()
    q.append((GOAL_BYTES, GOAL_BYTES.index(0), 0))
    # visited handled by table
    while q:
        sb, blank, d = q.popleft()
        if d >= depth:
            continue
        state = sb
        for nb in NEIGH[blank]:
            # swap blank and nb -> predecessor state
            ba = bytearray(state)
            ba[blank], ba[nb] = ba[nb], ba[blank]
            ns = bytes(ba)
            if ns not in table:
                table[ns] = d + 1
                q.append((ns, nb, d + 1))
    return table


def solve_astar(start, table=None, table_depth=0):
    start_b = bytes(start)
    if start_b == GOAL_BYTES:
        return 0
    if table is not None and start_b in table:
        return table[start_b]

    g = {start_b: 0}
    m0 = manhattan_bytes(start_b)
    h0_base = m0 + linear_conflict_bytes(start_b)
    if table is None:
        h0 = h0_base
    else:
        h0 = h0_base - table_depth
        if h0 < 0:
            h0 = 0
    blank0 = start_b.index(0)  # bytes has index
    # heap entries: (f, m, g, sb, blank, terminal)
    heap = [(h0, m0, 0, start_b, blank0, False)]
    expansions = 0
    GOALB = GOAL_BYTES
    while heap:
        f, m, gg, sb, blank, term = heapq.heappop(heap)
        if term:
            return f
        if gg > g.get(sb, 10 ** 9):
            continue
        if sb == GOALB:
            return gg
        expansions += 1
        if table is None and expansions > 900000:
            return None
        state = sb
        for nb in NEIGH[blank]:
            v = state[nb]
            nstate_ba = bytearray(state)
            nstate_ba[blank], nstate_ba[nb] = nstate_ba[nb], nstate_ba[blank]
            nb_bytes = bytes(nstate_ba)
            ng = gg + 1
            if ng < g.get(nb_bytes, 10 ** 9) or (table is not None and nb_bytes in table):
                # manhattan delta: tile v moves from nb to blank
                nm = m + MAN[v][blank] - MAN[v][nb]
                nlc = linear_conflict_bytes(nb_bytes)
                base_h = nm + nlc
                if table is not None and nb_bytes in table:
                    tf = ng + table[nb_bytes]
                    # push terminal candidate
                    heapq.heappush(heap, (tf, nm, ng, nb_bytes, nb, True))
                    # do not update g for terminal? allow
                    if ng < g.get(nb_bytes, 10 ** 9):
                        g[nb_bytes] = ng
                else:
                    if table is None:
                        nh = base_h
                    else:
                        nh = base_h - table_depth
                        if nh < 0:
                            nh = 0
                    nf = ng + nh
                    if ng < g.get(nb_bytes, 10 ** 9):
                        g[nb_bytes] = ng
                    heapq.heappush(heap, (nf, nm, ng, nb_bytes, nb, False))
    return None


def solve(start):
    start = tuple(start)
    if start == GOAL:
        return 0
    r = solve_astar(start)
    if r is not None:
        return r
    # hard path: meet in the middle
    for depth in (18, 20):
        table = bfs_table(depth)
        r = solve_astar(start, table, depth)
        if r is not None:
            return r
    return -1


def read_boards():
    data = sys.stdin.read().split()
    if not data:
        return []
    ints = list(map(int, data))
    if len(ints) > 16 and len(ints) == ints[0] * 16 + 1:
        T = ints[0]
        off = 1
        boards = []
        for _ in range(T):
            boards.append(ints[off:off + 16]); off += 16
        return boards
    if len(ints) % 16 == 0:
        boards = [ints[i:i + 16] for i in range(0, len(ints), 16)]
        return boards
    if len(ints) == 16:
        return [ints]
    return []


def main():
    boards = read_boards()
    out = []
    for b in boards:
        out.append(str(solve(b)))
    sys.stdout.write("\n".join(out) + ("\n" if out else ""))


if __name__ == "__main__":
    main()
