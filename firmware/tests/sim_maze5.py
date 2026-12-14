"""Run the firmware route cost on a 5x5 spiral corridor.

Unknown cells cost the same as known free cells. A step costs 1, plus 2 for
each missing cell of wall clearance, capped at 3. A shortcut is kept only when
it stays at least 3 cells off a wall. Corridor legs narrower than 0.72 m are
shifted to the channel centre.
"""

import heapq
import math

CELL = 0.07
PITCH = 0.677
SIZE = 112
ORIGIN = -(0.5 * SIZE + 0.5) * CELL
RADIUS = 0.124
CENTER_GAP = 5
DEFICIT_CAP = 3
ROUTE_MIN_GAP = 3

SPIRAL = [
    (0, 0), (1, 0), (2, 0), (3, 0), (4, 0),
    (4, 1), (4, 2), (4, 3), (4, 4),
    (3, 4), (2, 4), (1, 4), (0, 4),
    (0, 3), (0, 2), (0, 1),
    (1, 1), (2, 1), (3, 1),
    (3, 2), (3, 3),
    (2, 3), (1, 3),
    (1, 2), (2, 2),
]


def cell_center(x, y):
    return ORIGIN + (x + 0.5) * CELL, ORIGIN + (y + 0.5) * CELL


def world_to_cell(x, y):
    ix = int(math.floor((x - ORIGIN) / CELL))
    iy = int(math.floor((y - ORIGIN) / CELL))
    if 0 <= ix < SIZE and 0 <= iy < SIZE:
        return ix, iy
    return None


def maze_index(metres):
    return int(math.floor((metres + 0.5 * PITCH) / PITCH))


def path_neighbours():
    linked = set()
    for i in range(1, len(SPIRAL)):
        a, b = SPIRAL[i - 1], SPIRAL[i]
        linked.add((a, b))
        linked.add((b, a))
    return linked


def build():
    linked = path_neighbours()
    occupied = [[True] * SIZE for _ in range(SIZE)]
    for y in range(SIZE):
        for x in range(SIZE):
            wx, wy = cell_center(x, y)
            mx, my = maze_index(wx), maze_index(wy)
            if 0 <= mx < 5 and 0 <= my < 5:
                occupied[y][x] = False
    # Close every grid edge the spiral does not walk. The wall is one
    # occupancy cell thick, so a 677 mm opening stays wide enough to drive.
    for my in range(5):
        for mx in range(5):
            for dx, dy in ((1, 0), (0, 1)):
                nx, ny = mx + dx, my + dy
                if not (0 <= nx < 5 and 0 <= ny < 5):
                    continue
                if ((mx, my), (nx, ny)) in linked:
                    continue
                for y in range(SIZE):
                    for x in range(SIZE):
                        wx, wy = cell_center(x, y)
                        if dx == 1:
                            edge = (mx + 0.5) * PITCH
                            on_edge = abs(wx - edge) <= 0.5 * CELL
                            along = (my - 0.5) * PITCH <= wy <= (my + 0.5) * PITCH
                        else:
                            edge = (my + 0.5) * PITCH
                            on_edge = abs(wy - edge) <= 0.5 * CELL
                            along = (mx - 0.5) * PITCH <= wx <= (mx + 0.5) * PITCH
                        if on_edge and along:
                            occupied[y][x] = True
    gap = [[0] * SIZE for _ in range(SIZE)]
    for y in range(SIZE):
        for x in range(SIZE):
            if occupied[y][x]:
                gap[y][x] = 0
            else:
                left = 0 if x == 0 else gap[y][x - 1] + 1
                up = 0 if y == 0 else gap[y - 1][x] + 1
                gap[y][x] = min(left, up)
    for y in range(SIZE - 1, -1, -1):
        for x in range(SIZE - 1, -1, -1):
            right = 0 if x + 1 == SIZE else gap[y][x + 1] + 1
            down = 0 if y + 1 == SIZE else gap[y + 1][x] + 1
            gap[y][x] = min(gap[y][x], right, down)
    return occupied, gap


def hits_wall(occupied, x_m, y_m):
    cell = world_to_cell(x_m, y_m)
    if cell is None:
        return True
    ix, iy = cell
    extent = 3
    for row in range(iy - extent, iy + extent + 1):
        for col in range(ix - extent, ix + extent + 1):
            if not (0 <= col < SIZE and 0 <= row < SIZE) or not occupied[row][col]:
                continue
            cx, cy = cell_center(col, row)
            x_gap = max(0.0, abs(x_m - cx) - 0.5 * CELL)
            y_gap = max(0.0, abs(y_m - cy) - 0.5 * CELL)
            if x_gap * x_gap + y_gap * y_gap <= RADIUS * RADIUS:
                return True
    return False


def deficit(gap, x, y):
    missing = 0 if gap[y][x] >= CENTER_GAP else CENTER_GAP - gap[y][x]
    return min(DEFICIT_CAP, missing)


def line_clear(occupied, gap, ax, ay, bx, by):
    span = max(abs(bx - ax), abs(by - ay))
    samples = max(1, math.ceil(span / (0.5 * CELL)))
    for sample in range(samples + 1):
        fraction = sample / samples
        x_m = ax + fraction * (bx - ax)
        y_m = ay + fraction * (by - ay)
        cell = world_to_cell(x_m, y_m)
        if cell is None or hits_wall(occupied, x_m, y_m):
            return False
        ix, iy = cell
        if occupied[iy][ix] or gap[iy][ix] < ROUTE_MIN_GAP:
            return False
    return True


def search(occupied, gap, start, goal):
    sx, sy = start
    gx, gy = goal
    def h(x, y):
        return abs(x - gx) + abs(y - gy)
    inf = 10 ** 9
    gscore = [[inf] * SIZE for _ in range(SIZE)]
    parent = [[None] * SIZE for _ in range(SIZE)]
    gscore[sy][sx] = 0
    heap = [(h(sx, sy), 0, sx, sy)]
    seen = 0
    while heap:
        _, g, x, y = heapq.heappop(heap)
        if g != gscore[y][x]:
            continue
        seen += 1
        if (x, y) == (gx, gy):
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if not (0 <= nx < SIZE and 0 <= ny < SIZE) or occupied[ny][nx]:
                continue
            cx, cy = cell_center(nx, ny)
            if hits_wall(occupied, cx, cy):
                continue
            step = 1 + 2 * deficit(gap, nx, ny)
            ng = g + step
            if ng < gscore[ny][nx]:
                gscore[ny][nx] = ng
                parent[ny][nx] = (x, y)
                heapq.heappush(heap, (ng + h(nx, ny), ng, nx, ny))
    if parent[gy][gx] is None and (sx, sy) != (gx, gy):
        raise SystemExit(f"no route after {seen} expansions")
    cells = [(gx, gy)]
    while cells[-1] != (sx, sy):
        cells.append(parent[cells[-1][1]][cells[-1][0]])
    cells.reverse()
    return cells


def corners(cells):
    points = []
    previous = None
    for i in range(1, len(cells) - 1):
        ax, ay = cells[i - 1]
        bx, by = cells[i]
        cx, cy = cells[i + 1]
        direction = (bx - ax, by - ay)
        nxt = (cx - bx, cy - by)
        if nxt != direction:
            points.append(cell_center(*cells[i]))
            previous = direction
    points.append(cell_center(*cells[-1]))
    return points


def shorten(occupied, gap, start, points):
    raw = [start] + points
    kept = []
    anchor = 0
    while anchor + 1 < len(raw):
        nxt = len(raw) - 1
        while nxt > anchor + 1 and not line_clear(occupied, gap, *raw[anchor], *raw[nxt]):
            nxt -= 1
        kept.append(raw[nxt])
        anchor = nxt
    return kept


def turns_of(start, points):
    count = 0
    previous = None
    frm = start
    for point in points:
        dx, dy = point[0] - frm[0], point[1] - frm[1]
        if math.hypot(dx, dy) < 0.05:
            frm = point
            continue
        heading = math.atan2(dy, dx)
        if previous is not None and abs(math.remainder(heading - previous, math.tau)) > 0.5:
            count += 1
        previous = heading
        frm = point
    return count


def length_of(start, points):
    total = 0.0
    frm = start
    for point in points:
        total += math.hypot(point[0] - frm[0], point[1] - frm[1])
        frm = point
    return total


def main():
    seen = set()
    for i, (x, y) in enumerate(SPIRAL):
        if (x, y) in seen or not (0 <= x < 5 and 0 <= y < 5):
            raise SystemExit("bad spiral")
        seen.add((x, y))
        if i:
            px, py = SPIRAL[i - 1]
            if abs(x - px) + abs(y - py) != 1:
                raise SystemExit("spiral step is not a neighbour")
    if len(seen) != 25:
        raise SystemExit("spiral does not cover 5x5")

    occupied, gap = build()
    start_m = (0.0, 0.0)
    goal_m = (2 * PITCH, 2 * PITCH)
    start = world_to_cell(*start_m)
    goal = world_to_cell(*goal_m)
    cells = search(occupied, gap, start, goal)
    points = shorten(occupied, gap, start_m, corners(cells))
    ideal = (len(SPIRAL) - 1) * PITCH
    route = length_of(start_m, points)
    print(f"waypoints {len(points)}")
    print(f"start ({start_m[0]:.3f}, {start_m[1]:.3f})")
    for i, point in enumerate(points):
        print(f"  {i}  ({point[0]:.3f}, {point[1]:.3f})")
    print(f"length {route:.3f} m   centreline {ideal:.3f} m   extra {100 * (route / ideal - 1):.0f}%")
    print(f"turns {turns_of(start_m, points)}")
    forced = 0
    prev = None
    frm = SPIRAL[0]
    for cell in SPIRAL[1:]:
        direction = (cell[0] - frm[0], cell[1] - frm[1])
        if prev is not None and direction != prev:
            forced += 1
        prev = direction
        frm = cell
    print(f"forced corridor turns {forced}")


if __name__ == "__main__":
    main()
