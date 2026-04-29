# Autonomous Warehouse Robot Navigation (Graph Algorithms)
# Problem Statement
    # In a modern smart warehouse, robots must quickly and efficiently navigate a grid-like layout to transport
    # packages. The warehouse floor is modeled as a two-dimensional grid where:
    # • Empty cells (represented as .) indicate free space where the robot can move.
    # • Obstacle cells (represented as X) indicate fixed barriers (e.g., shelving units) that cannot be
    #   traversed.
    # • Priority pathways (represented as P) are specially designated lanes where the robot can move at a
    #   lower cost (e.g., cost = 0.5) compared to normal cells (cost = 1). This helps speed up travel on these
    #   routes.

import heapq

class DijkstraPathfinder:
    """
    cell codes:
        'S'  - Start
        'D'  - Destination
        '.'  - Normal free cell (movement cost = 1)
        'P'  - Priority pathway (movement cost = 0.5)
        'X'  - Obstacle (cannot be entered)
    """

    def __init__(self, grid):
        self.grid = grid # 
        self.rows = len(grid)
        self.cols = len(grid[0]) if grid else 0

    def get_cost(self, row, col):
        """
        Returns the movement cost
        """
        cell = self.grid[row][col]
        if cell == 'P':
            return 0.5
        elif cell == 'X':
            return float('inf')   # makes it so you can pass through obsiculs
        else:
            return 1.0            # '.', 'S', 'D' all cost 1

    def get_neighbors(self, row, col):
        """
        Return valid places to move to in either up, down, left, or right direction
        """
        directions = [(-1, 0), (1, 0), (0, -1), (0, 1)]  # up, down, left, right
        neighbors = []
        for dr, dc in directions:
            nr, nc = row + dr, col + dc
            if 0 <= nr < self.rows and 0 <= nc < self.cols and self.grid[nr][nc] != 'X': # check bounds/ensure the neighbor isn't an obstacle
                neighbors.append((nr, nc))
        return neighbors

    def dijkstra(self, start, destination):
        """
        Find the minimum-cost path from start to destination using Dijkstra's algorithm.
        """
        # Priority queue entries: (cumulative_cost, row, col)
        heap = [(0, start[0], start[1])]
        cost_so_far = {start: 0} # track the minimum cost
        came_from = {start: None} # track how to reached each cell

        while heap:
            current_cost, row, col = heapq.heappop(heap)

            # early exit= destination reached
            if (row, col) == destination:
                # reconstruct path
                path = []
                node = destination
                while node is not None:
                    path.append(node)
                    node = came_from[node]
                path.reverse()
                return (current_cost, path)

            # skip if a shorter path to end is found
            if current_cost > cost_so_far.get((row, col), float('inf')):
                continue

            # looking at each valid neighbor
            for nr, nc in self.get_neighbors(row, col):
                new_cost = current_cost + self.get_cost(nr, nc)
                neighbor = (nr, nc)

                # update if a cheaper path to the neighbor is found
                if new_cost < cost_so_far.get(neighbor, float('inf')):
                    cost_so_far[neighbor] = new_cost
                    came_from[neighbor] = (row, col)
                    heapq.heappush(heap, (new_cost, nr, nc))

        # destination was never reached
        return (float('inf'), [])

# DISPLAYING RESULTS
def print_grid(grid, title="Grid"):
    """
    Print grid with title
    """
    print(f"\n{title}:")
    for row in grid:
        print(" ".join(row)) # print the original input


def visualize_path(grid, path):
    """
    Shows the path the robot took with * indicators
    """
    # Copy to avoid changing the original grid
    marked = [row[:] for row in grid]

    for (r, c) in path:
        cell = marked[r][c]
        if cell not in ('S', 'D'):   # keep start and destination labels
            marked[r][c] = '*'
    return marked


def run_scenario(label, grid, start, destination):
    """
    Used to just run everything at once.
    """
    print(f"\n\nScenario: {label}")

    print_grid(grid, "Original Grid") # display the original grid

    pathfinder = DijkstraPathfinder(grid) # run the dijkstrapath function and save it to a variable
    total_cost, path = pathfinder.dijkstra(start, destination) # find the total cost of the shortest path

    if total_cost == float('inf'):
        # no path found
        print("\nNo path found.")
    else:
        print(f"\nTotal cost: {total_cost}")
        print(f"Path: {path}")

        # Show the path
        marked_grid = visualize_path(grid, path)
        print_grid(marked_grid, "Path Visualization")



# TESTS
if __name__ == "__main__":

    # Original Warehouse Map
        # S . . . .
        # X X . X .
        # . P P . .
        # . X . . D
        # . . . X .
    warehouse_grid = [
        ['S', '.', '.', '.', '.'],
        ['X', 'X', '.', 'X', '.'],
        ['.', 'P', 'P', '.', '.'],
        ['.', 'X', '.', '.', 'D'],
        ['.', '.', '.', 'X', '.'],
    ]
    run_scenario("Original Warehouse Map", warehouse_grid, (0, 0), (3, 4))


    # Test A
        # S . . . .
        # . . . . .
        # . . . . .
        # . . . . .
        # . . . . D
    grid_a = [
        ['S', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', 'D'],
    ]
    run_scenario("Test A", grid_a, (0, 0), (4, 4))


    # Test B
        # S . X . .
        # X . X . .
        # . . . . .
        # . . . . .
        # . . . . D
    grid_b = [
        ['S', '.', 'X', '.', '.'],
        ['X', '.', 'X', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', 'D'],
    ]
    run_scenario("Test B", grid_b, (0, 0), (4, 4))


    # Test C
        # S . . . .
        # X X P P .
        # . . . . .
        # . . . . .
        # . X . . D
    grid_c = [
        ['S', '.', '.', '.', '.'],
        ['X', 'X', 'P', 'P', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', 'X', '.', '.', 'D'],
    ]
    run_scenario("Test C", grid_c, (0, 0), (4, 4))


    # Test D
        # S X . . .
        # X X . . .
        # . . . . .
        # . . . . .
        # . . . . D
    grid_d = [
        ['S', 'X', '.', '.', '.'],
        ['X', 'X', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', '.'],
        ['.', '.', '.', '.', 'D'],
    ]
    run_scenario("Test D", grid_d, (0, 0), (4, 4))