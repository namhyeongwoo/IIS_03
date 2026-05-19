"""
Algorithm registry — thin wrappers around AIMA search.py.

Usage
-----
    from algorithms import solve, REGISTRY

    result = solve(problem, 'astar')          # default
    result = solve(problem, 'greedy')

    for name in REGISTRY:
        result = solve(problem, name)

Adding a new algorithm
----------------------
    1. Import (or define) the search function.
    2. Add it to REGISTRY with a short name.
"""

from search import (
    astar_search,
    uniform_cost_search,
    best_first_graph_search,
    breadth_first_graph_search,
    depth_first_graph_search,
    iterative_deepening_search,
    recursive_best_first_search,
)


def _greedy(problem):
    """Greedy best-first search — f(n) = h(n) only.  Not cost-optimal."""
    return best_first_graph_search(problem, lambda n: problem.h(n))


def _rbfs(problem):
    """Recursive best-first search — A*-optimal, O(bd) memory."""
    return recursive_best_first_search(problem)


# ── Registry ──────────────────────────────────────────────────────────────────
# cost-optimal algorithms  ← use these for fair comparisons
# non-optimal algorithms   ← useful for speed/memory experiments

REGISTRY: dict = {
    # cost-optimal
    'astar':  astar_search,           # A* (graph search)
    'ucs':    uniform_cost_search,    # Dijkstra / uniform-cost
    'rbfs':   _rbfs,                  # recursive best-first (low memory)

    # non-optimal / incomplete for weighted graphs
    'greedy': _greedy,                # greedy best-first: fast, suboptimal
    'bfs':    breadth_first_graph_search,   # optimal only for unit costs
    'dfs':    depth_first_graph_search,     # incomplete, no cost guarantee
    'ids':    iterative_deepening_search,   # depth-optimal, not cost-optimal
}

OPTIMAL = {'astar', 'ucs', 'rbfs'}   # algorithms that guarantee min-cost


def solve(problem, algorithm: str = 'astar'):
    """
    Run *algorithm* on *problem* and return the goal Node (or None).

    Raises ValueError for unknown algorithm names.
    """
    fn = REGISTRY.get(algorithm)
    if fn is None:
        raise ValueError(
            f"Unknown algorithm {algorithm!r}. "
            f"Available: {sorted(REGISTRY)}"
        )
    return fn(problem)
