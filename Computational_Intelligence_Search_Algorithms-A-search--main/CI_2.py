import heapq

class SearchAgent:
    def __init__(self, graph):
        self.graph = graph

    def astar(self, start, goal):
        # ---------- BASIC VALIDATIONS ----------
        if not self.graph:
            print("Error: Graph is empty")
            return

        if start not in self.graph or goal not in self.graph:
            print("Error: Start or Goal node not found")
            return

        # Negative edge check (A* condition)
        for u in self.graph:
            for v, w in self.graph[u]:
                if w < 0:
                    print("Error: A* does not allow negative edge weights")
                    return

        # ---------- START = GOAL ----------
        if start == goal:
            print("\nOptimal Path:", [start])
            print("Total Cost g(n): 0")
            print("f(n) = g(n) + h(n) = 0")
            return

        # ---------- GET HEURISTIC ----------
        heuristic = get_heuristic(self.graph, goal)
        if heuristic is None:
            return

        # ---------- FRINGE ----------
        fringe = []
        heapq.heappush(fringe, (heuristic[start], 0, start, [start]))

        explored = set()
        itr = 1

        print("\nIter | Fringe (f,g,node,path) | Explored")
        print("-" * 75)

        while fringe:
            print(f"{itr:>4} | {fringe} | {explored}")
            itr += 1

            f, g, node, path = heapq.heappop(fringe)

            if node in explored:
                continue

            explored.add(node)

            # ---------- GOAL TEST ----------
            if node == goal:
                print("\nOptimal A* Path:", path)
                print("Total Cost g(n):", g)
                print("Final f(n):", f)
                return

            # ---------- EXPANSION ----------
            for child, cost in self.graph[node]:
                if child in explored:
                    continue

                new_g = g + cost
                new_f = new_g + heuristic[child]
                new_path = path + [child]

                # ---------- DOMINANCE CHECK ----------
                skip = False
                for i, (of, og, on, op) in enumerate(fringe):
                    if on == child:
                        if og <= new_g:
                            skip = True
                        else:
                            fringe[i] = (new_f, new_g, child, new_path)
                            heapq.heapify(fringe)
                        break

                if not skip:
                    heapq.heappush(fringe, (new_f, new_g, child, new_path))

        print("Error: Goal not reachable")

def get_heuristic(graph, goal):
    heuristic = {}
    print("\nEnter heuristic values h(n)")
    print("(Goal node heuristic is always 0)")
    for node in sorted(graph.keys()):
        if node == goal:
            heuristic[node] = 0
        else:
            try:
                h = int(input(f"h({node}) = "))
                if h < 0:
                    print("Error: Heuristic values must be non-negative")
                    return None
                heuristic[node] = h
            except ValueError:
                print("Invalid input! Please enter an integer.")
                return None
    return heuristic

# ---------- MAIN BLOCK FOR USER INPUT ----------
if __name__ == "__main__":
    user_graph = {}
    
    try:
        num_nodes = int(input("Enter the number of nodes: "))
        for _ in range(num_nodes):
            node = input("Enter node name: ").upper()
            user_graph[node] = []
            
        num_edges = int(input("Enter the number of edges: "))
        print("Enter edges in format: Source Destination Cost (e.g., A B 4)")
        for _ in range(num_edges):
            u, v, w = input().split()
            user_graph[u.upper()].append((v.upper(), int(w)))

        start_node = input("\nEnter Start Node: ").upper()
        goal_node = input("Enter Goal Node: ").upper()

        agent = SearchAgent(user_graph)
        agent.astar(start_node, goal_node)
        
    except (ValueError, KeyError) as e:
        print(f"Input Error: {e}. Please ensure nodes exist and costs are integers.")