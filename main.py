"""64-Maze Blitz solver.

Reads the single batch file /input/<id>.in and writes one shortest-path
distance per maze to /output/<id>.out (directories overridable through
MAZE_INPUT_DIR / MAZE_OUTPUT_DIR for local testing).

Algorithm: bit-parallel BFS.  The whole grid (rows joined by '\\n', so the
stride is C+1 and row wrap lands on a newline "wall" bit) is packed into a
Python int, one bit per cell, first cell most significant.  One BFS level
is then a handful of C-implemented big-int shifts/ands:

    frontier = neighbours(frontier) & remaining_open_cells

which beats a per-cell Python loop by roughly an order of magnitude on
ordinary mazes.  Its weakness is a maze whose shortest path is very long
while the frontier stays tiny (a snake corridor): then each big-int step
discovers almost nothing.  So every 32 levels we check how many new cells
the last chunk discovered; if the average frontier is too small for the
grid size, we convert the visited bitmask back to a bytearray and finish
with a plain queue BFS seeded from the current frontier.  That keeps the
worst case close to plain BFS while keeping the common case bit-parallel.

Search starts from whichever of S/E sits later in the grid (lower bits),
so the frontier int starts small and grows.
"""

from os import environ, listdir, makedirs

# Byte-translation tables (built once at import).
_BIT = bytes(48 if i in (35, 10) else 49 for i in range(256))   # wall/'\n' -> '0', else '1'
_WALL3 = bytes(3 if i in (35, 10) else 0 for i in range(256))   # wall/'\n' -> 3, else 0
_BIN1 = bytes(1 if i == 49 else 0 for i in range(256))          # '1' -> 1, else 0


def _plain_finish(grid, stride, n, visited_mask, frontier, dist, target):
    """Finish BFS with a plain queue, seeded from a bit-parallel frontier.

    visited_mask holds every cell already reached at distance <= dist;
    frontier is the subset reached at exactly dist.  Returns the distance
    to target, or -1 if it is unreachable.
    """
    va_bytes = format(visited_mask, "0%db" % n).encode().translate(_BIN1)
    body = (int.from_bytes(grid.translate(_WALL3), "big")
            | int.from_bytes(va_bytes, "big")).to_bytes(n, "big")
    # Pad one wall row top and bottom so neighbour offsets never wrap
    # around the ends of the bytearray; left/right wrap hits '\\n' cells.
    vis = bytearray(b"\x03" * stride + body + b"\x03" * stride)
    vis[target + stride] = 2
    queue = []
    f = frontier
    while f:
        lsb = f & -f
        queue.append(n - lsb.bit_length() + stride)
        f ^= lsb
    head = 0
    append = queue.append
    while head < len(queue):
        end = len(queue)
        dist += 1
        while head < end:
            p = queue[head]
            head += 1
            nb = p - 1
            v = vis[nb]
            if not v:
                vis[nb] = 1
                append(nb)
            elif v == 2:
                return dist
            nb = p + 1
            v = vis[nb]
            if not v:
                vis[nb] = 1
                append(nb)
            elif v == 2:
                return dist
            nb = p - stride
            v = vis[nb]
            if not v:
                vis[nb] = 1
                append(nb)
            elif v == 2:
                return dist
            nb = p + stride
            v = vis[nb]
            if not v:
                vis[nb] = 1
                append(nb)
            elif v == 2:
                return dist
    return -1


def solve_one(grid, cols):
    """Shortest S->E distance in one maze, or -1.  grid includes '\\n's."""
    stride = cols + 1
    n = len(grid)
    s = grid.find(b"S")
    e = grid.find(b"E")
    start, target = (s, e) if s > e else (e, s)
    open_mask = int(grid.translate(_BIT), 2)
    frontier = 1 << (n - 1 - start)
    target_bit = 1 << (n - 1 - target)
    remaining = open_mask ^ frontier
    dist = 0
    # Switch to plain BFS if a 32-level chunk discovers fewer than this
    # many cells: below ~n/900 new cells per level the big-int step costs
    # more than visiting those cells one by one in Python.  The first
    # check waits until level 64: checking at level 32 misfires on
    # ordinary random-wall mazes whose frontier is still ramping up
    # (measured 4x slower), while snake mazes lose almost nothing by
    # spending 64 bit-parallel levels before switching.
    min_chunk = max(4, n // 900) * 32
    prev_count = 1
    while frontier:
        for _ in range(32):
            dist += 1
            frontier = ((frontier << 1) | (frontier >> 1)
                        | (frontier << stride) | (frontier >> stride)) & remaining
            if frontier & target_bit:
                return dist
            remaining ^= frontier
            if not frontier:
                return -1
        count = (open_mask ^ remaining).bit_count()
        if dist >= 64 and count - prev_count < min_chunk:
            break
        prev_count = count
    return _plain_finish(grid, stride, n, open_mask ^ remaining,
                         frontier, dist, target)


def main():
    in_dir = environ.get("MAZE_INPUT_DIR", "/input")
    out_dir = environ.get("MAZE_OUTPUT_DIR", "/output")
    name = [fn for fn in listdir(in_dir) if fn.endswith(".in")][0]
    with open(in_dir + "/" + name, "rb") as fh:
        data = fh.read()
    pos = data.find(b"\n")
    total = int(data[:pos])
    pos += 1
    answers = []
    append = answers.append
    for _ in range(total):
        nl = data.find(b"\n", pos)
        rows, cols = map(int, data[pos:nl].split())
        pos = nl + 1
        size = rows * (cols + 1)
        append(solve_one(data[pos:pos + size], cols))
        pos += size
    out = ("\n".join(map(str, answers)) + "\n").encode()
    out_path = out_dir + "/" + name[:-3] + ".out"
    try:
        with open(out_path, "wb") as fh:
            fh.write(out)
    except FileNotFoundError:
        makedirs(out_dir, exist_ok=True)
        with open(out_path, "wb") as fh:
            fh.write(out)


if __name__ == "__main__":
    main()
