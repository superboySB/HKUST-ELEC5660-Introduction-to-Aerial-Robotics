import heapq
import numpy as np


def path_from_a_star(map_points, grid_size=(10,10,10)):
    points = np.asarray(map_points, dtype=float)
    limits = np.asarray(grid_size)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 2:
        raise ValueError("expected start, obstacles and goal in three dimensions")
    if not np.all(np.isfinite(points)) or np.any(points != np.floor(points)) or np.any(points < 1) or np.any(points > limits):
        raise ValueError("expected integer one-based cells inside the map")
    cells = list(map(tuple, points.astype(int)))
    start, goal = cells[0], cells[-1]
    blocks = set(cells[1:-1])
    if start in blocks or goal in blocks:
        raise ValueError("occupied start or goal")
    def heuristic(p):
        return sum(abs(a-b) for a,b in zip(p,goal))
    queue = [(heuristic(start),0,start)]
    dist, parent = {start:0}, {}
    while queue:
        _, g, p = heapq.heappop(queue)
        if g != dist[p]:
            continue
        if p == goal:
            path = [p]
            while path[-1] != start:
                path.append(parent[path[-1]])
            return np.asarray(path[::-1],dtype=float)-0.5
        for axis in range(3):
            for step in (-1,1):
                xyz = list(p)
                xyz[axis] += step
                q = tuple(xyz)
                if not 1 <= q[axis] <= limits[axis] or q in blocks or g+1 >= dist.get(q,float("inf")):
                    continue
                dist[q], parent[q] = g+1, p
                heapq.heappush(queue,(g+1+heuristic(q),g+1,q))
    raise ValueError("no six-connected path")
