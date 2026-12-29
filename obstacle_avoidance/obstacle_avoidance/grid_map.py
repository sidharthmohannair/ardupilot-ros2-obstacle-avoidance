"""A map of small squares that remembers obstacles, and A* to find a way through it."""
import heapq
import math

CELL = 0.5  # size of one square in metres
HITS = 3  # a square is an obstacle after this many lidar hits
KEEP_OUT = 1.25  # never plan closer than this to an obstacle, in metres
COMFORT = 2.5  # closer than this is allowed, but costs extra

STEPS = [(dx, dy, math.hypot(dx, dy)) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]


class GridMap:
    def __init__(self, half_size=50.0):
        self.limit = int(half_size / CELL)
        self.hits = {}
        self.blocked = set()
        self.room = {}  # square -> distance to the nearest obstacle, if below COMFORT
        reach = int(COMFORT / CELL)
        self.disc = [
            (dx, dy, math.hypot(dx, dy) * CELL)
            for dx in range(-reach, reach + 1) for dy in range(-reach, reach + 1)
            if math.hypot(dx, dy) * CELL < COMFORT]

    @staticmethod
    def to_cell(x, y):
        return round(x / CELL), round(y / CELL)

    @staticmethod
    def to_metres(cell):
        return cell[0] * CELL, cell[1] * CELL

    def add_hit(self, x, y):
        """The lidar saw something at x, y."""
        cell = self.to_cell(x, y)
        self.hits[cell] = self.hits.get(cell, 0) + 1
        if self.hits[cell] == HITS:
            self.blocked.add(cell)
            for dx, dy, distance in self.disc:
                near = cell[0] + dx, cell[1] + dy
                self.room[near] = min(self.room.get(near, COMFORT), distance)

    def clearance(self, cell):
        return self.room.get(cell, COMFORT)

    def cost(self, cell):
        """1 in open space, up to 4 close to an obstacle."""
        return 1 + 3 * (COMFORT - self.clearance(cell)) / (COMFORT - KEEP_OUT)

    def find_path(self, start, goal):
        """A*: list of points from start to goal in metres, or None if there is no way."""
        start, goal = self.to_cell(*start), self.to_cell(*goal)
        queue = [(0.0, start)]
        best = {start: 0.0}
        came_from = {}
        done = set()
        while queue:
            _, cell = heapq.heappop(queue)
            if cell == goal:
                path = [cell]
                while cell in came_from:
                    cell = came_from[cell]
                    path.append(cell)
                return [self.to_metres(c) for c in reversed(path)]
            if cell in done:
                continue
            done.add(cell)
            here = self.clearance(cell)
            for dx, dy, length in STEPS:
                new = cell[0] + dx, cell[1] + dy
                if max(abs(new[0]), abs(new[1])) > self.limit or new in done:
                    continue
                room = self.clearance(new)
                # Already too close to something: only steps that lead away are allowed
                if room < KEEP_OUT and room <= here:
                    continue
                total = best[cell] + length * self.cost(new)
                if total < best.get(new, math.inf):
                    best[new] = total
                    came_from[new] = cell
                    guess = math.dist(new, goal)
                    heapq.heappush(queue, (total + guess, new))
        return None

    def line_clearance(self, a, b):
        """Smallest clearance on the straight line from a to b."""
        steps = max(1, int(math.dist(a, b) / (CELL / 2)))
        return min(
            self.clearance(self.to_cell(
                a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps))
            for i in range(steps + 1))

    def next_point(self, position, path, look_ahead=4.0):
        """The farthest path point that can be reached in a straight line, without
        getting closer to an obstacle than the path itself does."""
        target, room = path[min(1, len(path) - 1)], COMFORT
        for point in path[1:]:
            room = min(room, self.clearance(self.to_cell(*point)))
            if math.dist(position, point) > look_ahead:
                break
            if self.line_clearance(position, point) >= room:
                target = point
        return target
