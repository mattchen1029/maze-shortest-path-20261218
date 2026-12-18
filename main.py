# Fastest maze shortest path: bidirectional BFS on a wall-padded byte grid.
# Reads the sole /input/<id>.in, writes one answer per maze to /output/<id>.out.
# Falls back to stdin/stdout when /input is absent (local testing only).
import os
import sys


def astar(grid, start, goal, w):
    # A* with Manhattan heuristic, ties broken toward deeper nodes: on open
    # or lightly-walled grids this walks almost straight to the goal instead
    # of flooding the whole diamond. Returns None if it expands too many
    # nodes (twisty/unreachable mazes), so the caller falls back to BFS.
    import heapq

    grid[start] = 46
    grid[goal] = 46
    sr, sc = divmod(start, w)
    er, ec = divmod(goal, w)
    dist = [-1] * len(grid)
    dist[start] = 0
    heap = [(abs(sr - er) + abs(sc - ec), 0, start, sr, sc)]
    push = heapq.heappush
    pop = heapq.heappop
    pops = 0
    while heap:
        _, negd, pos, r, c = pop(heap)
        d = -negd
        if pos == goal:
            return d
        if d != dist[pos]:
            continue
        pops += 1
        if pops > 35000:
            return None
        nd = d + 1
        nb = pos - 1
        if grid[nb] == 46 and (dist[nb] < 0 or nd < dist[nb]):
            dist[nb] = nd
            push(heap, (nd + abs(r - er) + abs(c - 1 - ec), -nd, nb, r, c - 1))
        nb = pos + 1
        if grid[nb] == 46 and (dist[nb] < 0 or nd < dist[nb]):
            dist[nb] = nd
            push(heap, (nd + abs(r - er) + abs(c + 1 - ec), -nd, nb, r, c + 1))
        nb = pos - w
        if grid[nb] == 46 and (dist[nb] < 0 or nd < dist[nb]):
            dist[nb] = nd
            push(heap, (nd + abs(r - 1 - er) + abs(c - ec), -nd, nb, r - 1, c))
        nb = pos + w
        if grid[nb] == 46 and (dist[nb] < 0 or nd < dist[nb]):
            dist[nb] = nd
            push(heap, (nd + abs(r + 1 - er) + abs(c - ec), -nd, nb, r + 1, c))
    return -1


def solve_maze(lines):
    c = len(lines[0])
    w = c + 2
    wall = b"#" * w
    grid = bytearray(wall + b"#" + b"##".join(lines) + b"#" + wall)
    start = grid.find(83)  # 'S'
    goal = grid.find(69)  # 'E'
    if len(grid) > 20000 and grid.count(35) * 10 <= len(grid) * 3:
        answer = astar(grid, start, goal, w)
        if answer is not None:
            return answer
    grid[start] = 97  # side A marker 'a'
    grid[goal] = 98  # side B marker 'b'
    dist = [-1] * len(grid)
    dist[start] = 0
    dist[goal] = 0
    fa = [start]
    fb = [goal]
    da = 0
    db = 0
    best = -1
    append = list.append
    while fa and fb:
        if best >= 0 and da + db >= best - 1:
            break
        # Expand the smaller frontier (ties: the shallower side). Any path
        # not yet met is at least da+db+1 long, so the stop rule above
        # keeps the first recorded meeting optimal once it triggers.
        if len(fa) < len(fb) or (len(fa) == len(fb) and da <= db):
            frontier, own, other, d = fa, 97, 98, da
            fa = []
            da += 1
            nxt = fa
        else:
            frontier, own, other, d = fb, 98, 97, db
            fb = []
            db += 1
            nxt = fb
        nd = d + 1
        for pos in frontier:
            nb = pos - 1
            cell = grid[nb]
            if cell == 46:  # '.'
                grid[nb] = own
                dist[nb] = nd
                append(nxt, nb)
            elif cell == other:
                total = nd + dist[nb]
                if best < 0 or total < best:
                    best = total
            nb = pos + 1
            cell = grid[nb]
            if cell == 46:
                grid[nb] = own
                dist[nb] = nd
                append(nxt, nb)
            elif cell == other:
                total = nd + dist[nb]
                if best < 0 or total < best:
                    best = total
            nb = pos - w
            cell = grid[nb]
            if cell == 46:
                grid[nb] = own
                dist[nb] = nd
                append(nxt, nb)
            elif cell == other:
                total = nd + dist[nb]
                if best < 0 or total < best:
                    best = total
            nb = pos + w
            cell = grid[nb]
            if cell == 46:
                grid[nb] = own
                dist[nb] = nd
                append(nxt, nb)
            elif cell == other:
                total = nd + dist[nb]
                if best < 0 or total < best:
                    best = total
    return best


def solve(data):
    answers = []
    for chunk in data.rstrip(b"\n").split(b"\n\n"):
        if chunk:
            answers.append(str(solve_maze(chunk.split(b"\n"))))
    return ("\n".join(answers) + "\n").encode()


def main():
    if os.path.isdir("/input"):
        name = os.listdir("/input")[0]
        with open("/input/" + name, "rb") as f:
            data = f.read()
        out = "/output/" + name.rsplit(".", 1)[0] + ".out"
        with open(out, "wb") as f:
            f.write(solve(data))
    else:
        sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
