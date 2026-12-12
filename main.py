#!/usr/bin/env python3
"""64-Maze Blitz solver: bidirectional bitboard BFS on padded big ints.

Each maze row occupies C+1 bit positions: C cells plus the newline byte,
which becomes a permanently-zero guard column.  Because the input stride
(C chars + LF) equals the bitboard stride, the raw maze bytes translate
directly to a binary string whose int() value is the open-cell bitboard
(bit N-1-i for byte i).  Neighbour steps are then four shifts of that int,
and the guard column stops left/right shifts wrapping between rows.

Bidirectional BFS expands the smaller frontier one full level at a time
(frontier sizes are refreshed every fourth level of each side; stale
sizes only change the expansion order, never correctness).  Invariant:
before an expansion the two visited sets (distances <= df and <= db) are
disjoint, so any S-E path has length >= df+db+1; the first expansion
whose new frontier meets the other visited set therefore gives length
exactly df+db+1.  An empty frontier means that side's whole component
was explored without meeting, i.e. unreachable.

Long thin corridors are the bitboard's weak case: hundreds of layers,
each shifting an int as wide as the whole maze, to advance a one-cell
frontier.  So if after 16 expansions both frontiers are still tiny in a
large maze, the search restarts as a per-cell bidirectional BFS over a
bytearray state grid (wall / open / visited / frontier per side), whose
cost is proportional to cells actually visited.  There a meeting cell
must lie on the other frontier (an interior meeting would contradict
the disjointness invariant above), so frontier marks suffice and no
distance arrays are needed.
"""

import os

# open cells ('.', 'S', 'E') -> '1', everything else ('#', LF) -> '0'
_TABLE = bytes(49 if c in b".SE" else 48 for c in range(256))


def _per_cell(ascii_seg, width, spos, epos):
    """Bidirectional BFS over a bytearray state grid.

    States reuse the translated bytes: 48 wall, 49 open, 52 claimed by
    the forward search, 53 by the backward search.  Padded guard rows
    above and below keep neighbour offsets in range; the newline guard
    column does the same on the sides.  A neighbour claimed by the other
    side must lie on its current frontier (an interior meeting would
    contradict the disjointness invariant), so the distance is the sum
    of the two frontier depths with no distance arrays needed.  Each
    side's queue is a plain list with a head index and a level end, so
    a one-cell corridor frontier allocates nothing per level.
    """
    w = width
    grid = bytearray(b"0" * w + ascii_seg + b"0" * w)
    start = spos + w
    goal = epos + w
    grid[start] = 52
    grid[goal] = 53
    queue_f = [start]
    queue_b = [goal]
    head_f = head_b = 0
    end_f = end_b = 1
    df = db = 0
    append_f = queue_f.append
    append_b = queue_b.append
    while head_f < end_f and head_b < end_b:
        if end_f - head_f <= end_b - head_b:
            df += 1
            while head_f < end_f:
                p = queue_f[head_f]
                head_f += 1
                q = p + 1
                state = grid[q]
                if state == 49:
                    grid[q] = 52
                    append_f(q)
                elif state == 53:
                    return df + db
                q = p - 1
                state = grid[q]
                if state == 49:
                    grid[q] = 52
                    append_f(q)
                elif state == 53:
                    return df + db
                q = p + w
                state = grid[q]
                if state == 49:
                    grid[q] = 52
                    append_f(q)
                elif state == 53:
                    return df + db
                q = p - w
                state = grid[q]
                if state == 49:
                    grid[q] = 52
                    append_f(q)
                elif state == 53:
                    return df + db
            end_f = len(queue_f)
        else:
            db += 1
            while head_b < end_b:
                p = queue_b[head_b]
                head_b += 1
                q = p + 1
                state = grid[q]
                if state == 49:
                    grid[q] = 53
                    append_b(q)
                elif state == 52:
                    return df + db
                q = p - 1
                state = grid[q]
                if state == 49:
                    grid[q] = 53
                    append_b(q)
                elif state == 52:
                    return df + db
                q = p + w
                state = grid[q]
                if state == 49:
                    grid[q] = 53
                    append_b(q)
                elif state == 52:
                    return df + db
                q = p - w
                state = grid[q]
                if state == 49:
                    grid[q] = 53
                    append_b(q)
                elif state == 52:
                    return df + db
            end_b = len(queue_b)
    return -1


def _solve(open_bits, ascii_seg, nbits, width, spos, epos):
    """Shortest S->E distance, or -1.  Positions are byte offsets."""
    front_f = 1 << (nbits - 1 - spos)
    front_b = 1 << (nbits - 1 - epos)
    vis_f = front_f
    vis_b = front_b
    avail_f = open_bits ^ front_f
    avail_b = open_bits ^ front_b
    df = 0
    db = 0
    count_f = 1
    count_b = 1
    w = width
    checked = False
    while True:
        if count_f <= count_b:
            f = front_f
            nf = ((f << 1) | (f >> 1) | (f << w) | (f >> w)) & avail_f
            if nf & vis_b:
                return df + db + 1
            if not nf:
                return -1
            avail_f ^= nf
            vis_f |= nf
            front_f = nf
            df += 1
            if df & 3 == 0:
                count_f = nf.bit_count()
        else:
            f = front_b
            nf = ((f << 1) | (f >> 1) | (f << w) | (f >> w)) & avail_b
            if nf & vis_f:
                return df + db + 1
            if not nf:
                return -1
            avail_b ^= nf
            vis_b |= nf
            front_b = nf
            db += 1
            if db & 3 == 0:
                count_b = nf.bit_count()
        if not checked and df + db >= 16:
            checked = True
            if nbits >= 3000 and front_f.bit_count() <= 4 \
                    and front_b.bit_count() <= 4:
                return _per_cell(ascii_seg, width, spos, epos)


def _run(data):
    # first line: T
    nl = data.index(10)
    t = int(data[:nl])
    pos = nl + 1
    out = []
    append = out.append
    table = _TABLE
    for _ in range(t):
        nl = data.index(10, pos)
        sp = data.index(32, pos, nl)
        rows = int(data[pos:sp])
        cols = int(data[sp + 1:nl])
        width = cols + 1
        start = nl + 1
        end = start + rows * width
        seg = data[start:end]
        pos = end
        ascii_seg = seg.translate(table)
        open_bits = int(ascii_seg, 2)
        append(str(_solve(open_bits, ascii_seg, rows * width, width,
                          seg.index(83), seg.index(69))))
    return ("\n".join(out) + "\n").encode()


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    try:
        names = os.listdir(in_dir)
    except OSError:
        names = []
    if names:
        name = names[0]
        with open(os.path.join(in_dir, name), "rb") as fh:
            data = fh.read()
        result = _run(data)
        stem = name[:-3] if name.endswith(".in") else name
        with open(os.path.join(out_dir, stem + ".out"), "wb") as fh:
            fh.write(result)
    else:
        # listing's sample check: stdin -> stdout
        import sys
        sys.stdout.buffer.write(_run(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
