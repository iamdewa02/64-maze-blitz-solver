"""64-Maze Blitz solver (make.fun bounty).

Reads the batch from the only file in /input (<id>.in) and writes answers
to /output/<id>.out.  If /input is absent/empty (local sample check), it
reads standard input and writes standard output instead.

Input: first line T (1..64); per maze a line "R C" (2..120) followed by
R rows of C characters: '#' wall, '.' open, 'S' start, 'E' exit.
Output: T lines, the fewest 4-directional steps from S to E, or -1.

Hybrid exact strategy, chosen per maze by wall density:
* Open mazes (<15% walls): A* with Manhattan heuristic and
  depth-favouring tie-breaking.
* Medium density (15-40%): BFS with big-int bitmask frontiers
  (one bit per cell; a whole layer is a few C-level big-int ops).
* Dense/corridor mazes (>40%): flat-array BFS over a wall-padded grid.

Python 3.13, standard library only.
"""

import os
import sys
from heapq import heappop, heappush

# bytes translation: '#' -> '1', everything else -> '0' (for int(..., 2))
_WALL_TABLE = bytes(49 if i == 35 else 48 for i in range(256))
_mask_cache = {}


def _masks(w, h):
    key = (w, h)
    m = _mask_cache.get(key)
    if m is None:
        n = w * h
        all_mask = (1 << n) - 1
        # Bit layout: cell i = r*w + c sits at bit n-1-i, so c == 0 is at
        # offset w-1 within its row block and c == w-1 at offset 0.
        col_first = col_last = 0
        for r in range(h):
            base = (h - 1 - r) * w
            col_first |= 1 << (base + w - 1)
            col_last |= 1 << base
        m = (all_mask, all_mask ^ col_first, all_mask ^ col_last)
        _mask_cache[key] = m
    return m


def _bitmask_bfs(data, w, h, s, e):
    n = w * h
    walls = int(data.translate(_WALL_TABLE), 2)
    all_mask, not_first, not_last = _masks(w, h)
    goal = 1 << (n - 1 - e)
    front = 1 << (n - 1 - s)
    remaining = (all_mask ^ walls) ^ front
    d = 0
    while front:
        if front & goal:
            return d
        front = (
            ((front & not_first) << 1)
            | ((front & not_last) >> 1)
            | (front << w)
            | (front >> w)
        ) & remaining
        remaining ^= front
        d += 1
    return -1


def _padded(data, w, h):
    """Wall-padded flat bytes; neighbours are +-1 / +-W with no checks."""
    W = w + 2
    wall_row = b"#" * W
    rows = [wall_row]
    for r in range(h):
        rows.append(b"#" + data[r * w:(r + 1) * w] + b"#")
    rows.append(wall_row)
    return b"".join(rows), W


def _flat_bfs(data, w, h, s, e):
    grid, W = _padded(data, w, h)
    sr, sc = divmod(s, w)
    er, ec = divmod(e, w)
    start = (sr + 1) * W + sc + 1
    goal = (er + 1) * W + ec + 1
    dist = [-1] * len(grid)
    dist[start] = 0
    queue = [start]
    head = 0
    wall = 35  # '#'
    while head < len(queue):
        i = queue[head]
        head += 1
        d = dist[i] + 1
        for j in (i - 1, i + 1, i - W, i + W):
            if dist[j] < 0 and grid[j] != wall:
                if j == goal:
                    return d
                dist[j] = d
                queue.append(j)
    return -1


def _astar(data, w, h, s, e):
    grid, W = _padded(data, w, h)
    sr, sc = divmod(s, w)
    er, ec = divmod(e, w)
    start = (sr + 1) * W + sc + 1
    goal = (er + 1) * W + ec + 1
    gr, gc = er + 1, ec + 1
    dist = {start: 0}
    # (f, -g, index): depth-favouring tie-break keeps expansions near path
    pq = [(abs(er - sr) + abs(ec - sc), 0, start)]
    wall = 35
    while pq:
        _, neg_d, i = heappop(pq)
        d = -neg_d
        if dist.get(i) != d:
            continue
        if i == goal:
            return d
        r, c = divmod(i, W)
        nd = d + 1
        for j, nr, nc in ((i - 1, r, c - 1), (i + 1, r, c + 1),
                          (i - W, r - 1, c), (i + W, r + 1, c)):
            if grid[j] != wall and nd < dist.get(j, 1 << 30):
                dist[j] = nd
                heappush(pq, (nd + abs(gr - nr) + abs(gc - nc), -nd, j))
    return -1


def _solve_one(rows, r, c):
    data = b"".join(rows)
    s = data.find(83)  # 'S'
    e = data.find(69)  # 'E'
    if s < 0 or e < 0:
        return -1
    density = data.count(35) / (r * c)  # '#'
    if density < 0.15:
        return _astar(data, c, r, s, e)
    if density <= 0.40:
        return _bitmask_bfs(data, c, r, s, e)
    return _flat_bfs(data, c, r, s, e)


def solve_bytes(raw):
    """Parse one batch (bytes) and return the answer text (bytes)."""
    tokens = raw.split()
    if not tokens:
        return b""
    t = int(tokens[0])
    idx = 1
    out = []
    for _ in range(t):
        r = int(tokens[idx])
        c = int(tokens[idx + 1])
        idx += 2
        rows = tokens[idx:idx + r]
        idx += r
        out.append(str(_solve_one(rows, r, c)))
    return ("\n".join(out) + "\n").encode()


def main():
    in_dir = "/input"
    names = []
    if os.path.isdir(in_dir):
        names = [n for n in os.listdir(in_dir) if n.endswith(".in")]
    if names:
        name = sorted(names)[0]
        with open(os.path.join(in_dir, name), "rb") as f:
            raw = f.read()
        result = solve_bytes(raw)
        os.makedirs("/output", exist_ok=True)
        out_name = name[:-3] + ".out"
        with open(os.path.join("/output", out_name), "wb") as f:
            f.write(result)
    else:
        # Local sample check fallback: stdin -> stdout.
        raw = sys.stdin.buffer.read()
        if raw.strip():
            sys.stdout.buffer.write(solve_bytes(raw))


if __name__ == "__main__":
    main()
