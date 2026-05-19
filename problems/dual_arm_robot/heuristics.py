"""
Heuristic functions for the Dual-Arm Mobile Robot problem.

Each heuristic has signature:  h(problem, node) -> float

To add a new heuristic:
  1. Define it as a module-level function below.
  2. Register it in REGISTRY with a short name.

Admissibility note
------------------
A heuristic is admissible iff h(n) <= true cost to goal for every node n.
h0 and h1 are admissible; h2 is not (overestimates when batch-collecting
objects along the same route is possible).
"""


def h0(problem, node):
    """Zero heuristic — reduces A* to uniform-cost search (Dijkstra)."""
    return 0


def h1(problem, node):
    """
    Admissible lower bound.

    For each undelivered object, adds the shortest distance (doors and hand
    constraints ignored) from the object's current location to its goal.
    If the object is held by the robot, uses the robot's location as the
    object's current position.
    """
    loc, _, _, ol, _ = problem._dec(node.state)
    return sum(
        problem.dist(loc if oloc == 'held' else oloc, problem.goal_locs[obj])
        for obj, oloc in ol.items()
        if oloc != problem.goal_locs[obj]
    )


def h2(problem, node):
    """
    Non-admissible, stronger guidance.

    H1 + the shortest distance from the robot to the nearest object
    that has not yet been picked up.  Overestimates when the robot can
    collect multiple objects along the same route.
    """
    loc, _, _, ol, _ = problem._dec(node.state)
    base = h1(problem, node)
    uncollected = [
        oloc for obj, oloc in ol.items()
        if oloc != 'held' and oloc != problem.goal_locs[obj]
    ]
    return base + (min(problem.dist(loc, p) for p in uncollected) if uncollected else 0)


def h3(problem, node):
    """
    Admissible: H1 + 2 per closed door that must be opened.

    A door is considered necessary if the door-free shortest path between
    any undelivered object (or the robot holding it) and its goal passes
    *through* that door — i.e., the path cost equals the sum of the two
    half-distances through the door's endpoints.

    Since H1 ignores door-open costs entirely, adding the minimum open
    cost (2 per door) for each needed door is still a lower bound.
    """
    loc, _, _, ol, ds = problem._dec(node.state)
    base = h1(problem, node)

    needed = set()
    for door, state in ds.items():
        if state != 'closed':
            continue
        da, db = problem._door_of[door]
        for obj, oloc in ol.items():
            if oloc == problem.goal_locs[obj]:
                continue
            src  = loc if oloc == 'held' else oloc
            goal = problem.goal_locs[obj]
            # Shortest door-free path goes through (da→db) or (db→da)
            best_via = min(
                problem.dist(src, da) + problem.dist(db, goal),
                problem.dist(src, db) + problem.dist(da, goal),
            )
            if best_via <= problem.dist(src, goal):
                needed.add(door)
                break  # one object is enough to mark this door as needed

    return base + 2 * len(needed)


# ── Registry ──────────────────────────────────────────────────────────────────
# Add new heuristics here to make them available everywhere.

REGISTRY: dict = {
    'h0': h0,   # zero / UCS baseline
    'h1': h1,   # admissible relaxed-distance sum
    'h2': h2,   # non-admissible: H1 + nearest-uncollected
    'h3': h3,   # admissible: H1 + door-open lower bound
}
