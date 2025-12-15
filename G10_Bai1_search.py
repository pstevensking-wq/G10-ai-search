from collections import deque
import heapq

# -------- Graph for Figure 1.2 (A–J) --------
# Undirected graph: each edge has cost 1
graph = {
    "A": ["B", "E"],
    "B": ["A", "C"],
    "C": ["B", "D", "G"],   # G is an extra intersection
    "D": ["C", "H"],
    "E": ["A", "F", "I"],
    "F": ["E"],
    "G": ["C"],
    "H": ["D", "J"],
    "I": ["E", "J"],
    "J": ["H", "I"],
}

# Heuristic h(n): guessed distance from node to goal J
heuristic = {
    "A": 3,
    "B": 4,
    "C": 3,
    "D": 2,
    "E": 2,
    "F": 3,
    "G": 4,
    "H": 1,
    "I": 1,
    "J": 0,
}

# -------- Breadth-First Search (BFS) --------
def bfs(graph, start, goal):
    """Return shortest path (fewest steps) from start to goal using BFS."""
    queue = deque([(start, [start])])  # (current_node, path_so_far)
    visited = {start}

    while queue:
        node, path = queue.popleft()

        if node == goal:
            return path

        for neighbor in graph[node]:
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append((neighbor, path + [neighbor]))

    return None  # no path found


# -------- Depth-First Search (DFS) --------
def dfs(graph, start, goal, path=None, visited=None):
    """Return first path found from start to goal using DFS."""
    if path is None:
        path = [start]
    if visited is None:
        visited = {start}

    if start == goal:
        return path

    for neighbor in graph[start]:
        if neighbor not in visited:
            visited.add(neighbor)
            result = dfs(graph, neighbor, goal, path + [neighbor], visited)
            if result is not None:
                return result

    return None  # no path found


# -------- A* Search --------
def astar(graph, start, goal, h):
    """Return shortest path from start to goal using A*."""
    # priority queue items: (f, g, node, path)
    frontier = [(h[start], 0, start, [start])]
    best_g = {start: 0}

    while frontier:
        f, g, node, path = heapq.heappop(frontier)

        if node == goal:
            return path

        # If we already found a better way to this node, skip
        if g > best_g.get(node, float("inf")):
            continue

        for neighbor in graph[node]:
            new_g = g + 1  # each edge has cost 1
            if new_g < best_g.get(neighbor, float("inf")):
                best_g[neighbor] = new_g
                new_f = new_g + h[neighbor]
                heapq.heappush(frontier, (new_f, new_g, neighbor, path + [neighbor]))

    return None  # no path found


# -------- Quick test --------
print("BFS path A→J:", bfs(graph, "A", "J"))
print("DFS path A→J:", dfs(graph, "A", "J"))
print("A*  path A→J:", astar(graph, "A", "J", heuristic))
