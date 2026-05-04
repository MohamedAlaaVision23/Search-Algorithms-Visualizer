import random
from collections import deque
import heapq
import matplotlib.pyplot as plt
import time

# ===============================
# Grid / Maze Generation
# ===============================
def generate_grid(size=8, obstacle_density=0.3):
    def bfs_check(grid, start, goal):
        visited = set([start])
        queue = deque([start])
        while queue:
            x, y = queue.popleft()
            if (x, y) == goal:
                return True
            for dx, dy in [(0,1),(1,0),(0,-1),(-1,0)]:
                nx, ny = x+dx, y+dy
                if 0<=nx<size and 0<=ny<size and grid[nx][ny]!='X' and (nx,ny) not in visited:
                    visited.add((nx,ny))
                    queue.append((nx,ny))
        return False

    for _ in range(100):
        grid = [['.' for _ in range(size)] for _ in range(size)]
        start = (random.randint(0,size-1), random.randint(0,size-1))
        goal = (random.randint(0,size-1), random.randint(0,size-1))
        while goal == start:
            goal = (random.randint(0,size-1), random.randint(0,size-1))
        grid[start[0]][start[1]]='S'
        grid[goal[0]][goal[1]]='G'
        num_obstacles = int(size*size*obstacle_density)
        for _ in range(num_obstacles*2):
            x, y = random.randint(0,size-1), random.randint(0,size-1)
            if (x,y) != start and (x,y) != goal and grid[x][y]=='.':
                grid[x][y]='X'
        if bfs_check(grid,start,goal):
            return grid, start, goal
    grid = [['.' for _ in range(size)] for _ in range(size)]
    grid[0][0]='S'
    grid[size-1][size-1]='G'
    return grid, (0,0), (size-1,size-1)

# ===============================
# Helpers
# ===============================
def get_neighbors(node, grid):
    x,y=node
    neighbors=[]
    for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
        nx,ny=x+dx,y+dy
        if 0<=nx<len(grid) and 0<=ny<len(grid[0]) and grid[nx][ny]==0:
            neighbors.append((nx,ny))
    return neighbors

def manhattan(a,b):
    return abs(a[0]-b[0])+abs(a[1]-b[1])

# ===============================
# Visualization (step by step)
# ===============================
def visualize_step(grid, path=[], visited=set(), start=None, goal=None):
    size=len(grid)
    plt.clf()
    for i in range(size):
        for j in range(size):
            if grid[i][j]==1:
                color='black'
            elif (i,j) in path:
                color='yellow'
            elif (i,j) in visited:
                color='blue'
            else:
                color='lightblue'
            plt.gca().add_patch(plt.Rectangle((j,size-1-i),1,1,color=color,ec='gray'))
    if start:
        sx,sy=start
        plt.gca().add_patch(plt.Rectangle((sy,size-1-sx),1,1,color='green'))
    if goal:
        gx,gy=goal
        plt.gca().add_patch(plt.Rectangle((gy,size-1-gx),1,1,color='red'))
    plt.xlim(0,size)
    plt.ylim(0,size)
    plt.gca().set_aspect('equal')
    plt.axis('off')
    plt.pause(0.2)

# ===============================
# BFS with step visualization
# ===============================
def bfs_animated(grid,start,goal):
    queue=deque([[start]])
    visited=set()
    while queue:
        path=queue.popleft()
        node=path[-1]
        if node==goal:
            visualize_step(grid,path,visited,start,goal)
            return path
        if node in visited:
            continue
        visited.add(node)
        visualize_step(grid,path,visited,start,goal)
        for n in get_neighbors(node,grid):
            if n not in visited:
                queue.append(path+[n])
    return None

# ===============================
# DFS with step visualization
# ===============================
def dfs_animated(grid,start,goal):
    stack=[[start]]
    visited=set()
    while stack:
        path=stack.pop()
        node=path[-1]
        if node==goal:
            visualize_step(grid,path,visited,start,goal)
            return path
        if node in visited:
            continue
        visited.add(node)
        visualize_step(grid,path,visited,start,goal)
        for n in get_neighbors(node,grid):
            if n not in visited:
                stack.append(path+[n])
    return None

# ===============================
# UCS with step visualization
# ===============================
def ucs_animated(grid,start,goal):
    queue=[[(start,0)]]
    visited=set()
    while queue:
        queue.sort(key=lambda p: sum(c for _,c in p))
        path=queue.pop(0)
        node,cost=path[-1]
        if node==goal:
            visualize_step(grid,[n for n,_ in path],visited,start,goal)
            return [n for n,_ in path]
        if node in visited:
            continue
        visited.add(node)
        visualize_step(grid,[n for n,_ in path],visited,start,goal)
        for n in get_neighbors(node,grid):
            if n not in visited:
                new_path=path.copy()
                new_path.append((n,1))
                queue.append(new_path)
    return None

# ===============================
# Greedy Best-First Search
# ===============================
def greedy_animated(grid,start,goal):
    queue=[(manhattan(start,goal), [start])]
    visited=set()
    while queue:
        queue.sort(key=lambda p:p[0])
        _, path=queue.pop(0)
        node=path[-1]
        if node==goal:
            visualize_step(grid,path,visited,start,goal)
            return path
        if node in visited:
            continue
        visited.add(node)
        visualize_step(grid,path,visited,start,goal)
        for n in get_neighbors(node,grid):
            if n not in visited:
                queue.append((manhattan(n,goal), path+[n]))
    return None

# ===============================
# A* Search
# ===============================
def astar_animated(grid,start,goal):
    queue=[(manhattan(start,goal), 0, [start])]
    visited=set()
    while queue:
        queue.sort(key=lambda p:p[0])
        _,cost,path=queue.pop(0)
        node=path[-1]
        if node==goal:
            visualize_step(grid,path,visited,start,goal)
            return path
        if node in visited:
            continue
        visited.add(node)
        visualize_step(grid,path,visited,start,goal)
        for n in get_neighbors(node,grid):
            if n not in visited:
                queue.append((manhattan(n,goal)+cost+1,cost+1,path+[n]))
    return None

# ===============================
# Main Program
# ===============================
def main():
    print("اختر نوع المشكلة:")
    print("1) Grid")
    print("2) Maze")
    choice=int(input("ادخل الرقم: "))

    grid, start, goal = generate_grid()
    grid_numeric=[[0 if cell=='.' or cell=='S' or cell=='G' else 1 for cell in row] for row in grid]

    print("اختر طريقة الحل:")
    print("1) BFS")
    print("2) DFS")
    print("3) UCS")
    print("4) Greedy Best-First")
    print("5) A* Search")
    algo_choice=int(input("ادخل الرقم: "))

    algorithms=[bfs_animated, dfs_animated, ucs_animated, greedy_animated, astar_animated]
    algorithm=algorithms[algo_choice-1]

    plt.ion()  # تفعيل الرسوم المتحركة
    start_time=time.time()
    path=algorithm(grid_numeric,start,goal)
    end_time=time.time()
    plt.ioff()

    if path:
        print(f"Path found! Length: {len(path)}")
        print(f"Execution time: {end_time-start_time:.4f} sec")
    else:
        print("No path found!")
    plt.show()

if __name__=="__main__":
    main()