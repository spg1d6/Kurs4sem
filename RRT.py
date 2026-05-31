import random
import math
import numpy as np
import matplotlib.pyplot as plt

WIDTH = 800
HEIGHT = 600

START = (50, 50)
FINISH = (750, 550)

step = 20
Finish_rad = 25
count = 3000

grid = np.zeros((HEIGHT, WIDTH))
# препятствия
grid[75:225, 75:175] = 1
grid[0:80, 200:350] = 1
grid[250:400, 0:80] = 1
grid[130:280, 200:350] = 1
grid[300:450, 125:300] = 1
grid[50:170, 400:520] = 1
grid[325:600, 400:500] = 1
grid[220:300, 450:600] = 1
grid[300:500, 550:600] = 1
grid[220:300, 450:600] = 1
grid[50:120, 520:650] = 1
grid[200:450, 650:800] = 1


def prepyatst(p1, p2):
    x1, y1 = p1
    x2, y2 = p2
    steps = int(max(abs(x2 - x1), abs(y2 - y1)))
    for i in range(steps + 1):
        t = i / max(steps, 1)
        x = int(x1 + (x2 - x1) * t)
        y = int(y1 + (y2 - y1) * t)
        if x < 0 or y < 0 or x >= WIDTH or y >= HEIGHT:
            return False
        if grid[y][x] == 1:
            return False
    return True


def distance(p1, p2):
    return math.hypot(p1[0] - p2[0], p1[1] - p2[1])


def nearest(nodes, point):
    best = nodes[0]
    best_dist = distance(best, point)
    for node in nodes:
        d = distance(node, point)
        if d < best_dist:
            best = node
            best_dist = d
    return best


def shag(from_node, to_point):
    angle = math.atan2(to_point[1] - from_node[1], to_point[0] - from_node[0])
    new_x = from_node[0] + step * math.cos(angle)
    new_y = from_node[1] + step * math.sin(angle)
    return (new_x, new_y)


def build_path(parents, finish):
    path = [finish]
    current = finish
    while current in parents:
        current = parents[current]
        path.append(current)
    path.reverse()
    return path


def rrt():
    nodes = [START]
    parents = {}
    for _ in range(count):
        rand = (random.randint(0, WIDTH - 1), random.randint(0, HEIGHT - 1))
        near = nearest(nodes, rand)
        new = shag(near, rand)
        if prepyatst(near, new):
            nodes.append(new)
            parents[new] = near
            if distance(new, FINISH) < Finish_rad:
                parents[FINISH] = new
                path = build_path(parents, FINISH)
                return nodes, parents, path
    return nodes, parents, None


def rrt_star():
    nodes = [START]
    parents = {}
    costs = {}
    costs[START] = 0
    radius = 50

    for _ in range(count):
        rand = (random.randint(0, WIDTH - 1), random.randint(0, HEIGHT - 1))
        near = nearest(nodes, rand)
        new = shag(near, rand)
        if not prepyatst(near, new):
            continue
        best_parent = near
        best_cost = costs[near] + distance(near, new)
        for node in nodes:
            if distance(node, new) < radius:
                if prepyatst(node, new):
                    cost = costs[node] + distance(node, new)
                    if cost < best_cost:
                        best_cost = cost
                        best_parent = node
        nodes.append(new)
        parents[new] = best_parent
        costs[new] = best_cost
        for node in nodes:
            if node == new:
                continue
            if distance(node, new) < radius:
                new_cost = costs[new] + distance(new, node)
                if new_cost < costs.get(node, 999999):
                    if prepyatst(node, new):
                        parents[node] = new
                        costs[node] = new_cost
        if distance(new, FINISH) < Finish_rad:
            parents[FINISH] = new
            path = build_path(parents, FINISH)
            return nodes, parents, path
    return nodes, parents, None


def fast_sample(explored):
    while True:
        x = random.randint(0, WIDTH - 1)
        y = random.randint(0, HEIGHT - 1)
        ok = True
        for p in explored:
            if distance((x, y), p) < 30:
                ok = False
                break
        if ok:
            return (x, y)


def rand_shag(near, rand):
    new = shag(near, rand)
    if prepyatst(near, new):
        return new
    angle = random.uniform(0, 2 * math.pi)
    x = near[0] + step * math.cos(angle)
    y = near[1] + step * math.sin(angle)
    return (x, y)


def smooth_path(path):
    if path is None:
        return None
    new_path = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1:
            if prepyatst(path[i], path[j]):
                break
            j -= 1
        new_path.append(path[j])
        i = j
    return new_path


def fast_rrt():
    nodes = [START]
    parents = {}
    explored = []
    for _ in range(count):
        rand = fast_sample(explored)
        near = nearest(nodes, rand)
        new = rand_shag(near, rand)
        if prepyatst(near, new):
            nodes.append(new)
            parents[new] = near
            explored.append(new)
            if distance(new, FINISH) < Finish_rad:
                parents[FINISH] = new
                path = build_path(parents, FINISH)
                path = smooth_path(path)
                return nodes, parents, path
    return nodes, parents, None


def draw(nodes, parents, path, title):
    plt.figure(figsize=(10, 7))
    plt.imshow(grid, cmap="gray_r")
    for node in parents:
        parent = parents[node]
        plt.plot([node[0], parent[0]], [node[1], parent[1]], color="green", linewidth=0.7)
    if path is not None:
        px = [p[0] for p in path]
        py = [p[1] for p in path]
        plt.plot(px, py, color="blue", linewidth=3)
    plt.plot(START[0], START[1], "or", markersize=10)
    plt.plot(FINISH[0], FINISH[1], "ob", markersize=10)
    plt.title(title)
    plt.gca().invert_yaxis()
    plt.show()


nodes, parents, path = rrt()
draw(nodes, parents, path, "RRT")

nodes, parents, path = rrt_star()
draw(nodes, parents, path, "RRT*")

nodes, parents, path = fast_rrt()
draw(nodes, parents, path, "Fast-RRT")
