"""
Instrumented A* — records every expansion event for visualization.

Usage
-----
    from tracer import astar_trace
    trace, goal_node = astar_trace(problem)
"""

import heapq
from search import Node


def astar_trace(problem):
    """
    Run A* on problem, recording each expansion.

    Returns
    -------
    trace      : list of event dicts (one per expanded node)
    goal_node  : the goal Node, or None if unsolvable

    Each event includes:
        parent_step : index of the parent event in trace (None for root)
        depth       : depth of this node in the search tree
    """
    start = Node(problem.initial)

    _ctr = [0]
    def _push(node, parent_step=None):
        g = node.path_cost
        h = problem.h(node)
        _ctr[0] += 1
        heapq.heappush(_heap, (g + h, _ctr[0], node, parent_step))

    _heap = []
    _push(start, None)

    best_g   = {problem.initial: 0.0}
    explored = set()
    trace    = []

    while _heap:
        _, _, node, parent_step = heapq.heappop(_heap)

        if node.state in explored:
            continue
        if node.path_cost > best_g.get(node.state, float('inf')) + 1e-9:
            continue

        explored.add(node.state)
        current_step = len(trace)
        g_val = node.path_cost
        h_val = problem.h(node)

        event = {
            "step":           current_step,
            "parent_step":    parent_step,
            "depth":          node.depth,
            "state":          _state_dict(problem, node.state),
            "g":              g_val,
            "h":              h_val,
            "f":              g_val + h_val,
            "action":         _fmt_action(node.action),
            "action_type":    node.action[0] if node.action else None,
            "frontier_size":  0,
            "explored_count": len(explored),
            "top_frontier":   [],
        }
        trace.append(event)

        if problem.goal_test(node.state):
            snap = _snap(_heap, problem, explored, best_g, 14)
            event["frontier_size"] = snap["count"]
            event["top_frontier"]  = snap["top"]
            event["successors"]    = []
            return trace, node

        children = node.expand(problem)
        for child in children:
            if child.state not in explored:
                if child.path_cost < best_g.get(child.state, float('inf')):
                    best_g[child.state] = child.path_cost
                    _push(child, current_step)

        event["successors"] = _successor_info(problem, children)
        snap = _snap(_heap, problem, explored, best_g, 14)
        event["frontier_size"] = snap["count"]
        event["top_frontier"]  = snap["top"]

    return trace, None


# ── helpers ───────────────────────────────────────────────────────────────────

def _successor_info(problem, children):
    """Compact summary of each successor node (for visualization)."""
    goals = getattr(problem, 'goal_locs', {})
    result = []
    for child in children:
        g = child.path_cost
        h = problem.h(child)
        sd = _state_dict(problem, child.state)
        rem = sum(1 for obj, loc in (sd.get('objs') or {}).items()
                  if loc != goals.get(obj))
        result.append({
            "action":      _fmt_action(child.action),
            "action_type": child.action[0] if child.action else None,
            "g": g, "h": h, "f": g + h,
            "robot": sd.get('robot'),
            "lh":    sd.get('lh'),
            "rh":    sd.get('rh'),
            "rem":   rem,
        })
    result.sort(key=lambda x: x['f'])
    return result


def _snap(heap, problem, explored, best_g, top_n):
    """Scan heap lazily, return count of valid entries + top N by f."""
    valid = []
    for (_, __, node, _ps) in heap:
        if node.state in explored:
            continue
        if node.path_cost > best_g.get(node.state, float('inf')) + 1e-9:
            continue
        g = node.path_cost
        h = problem.h(node)
        valid.append((g + h, g, h, node))

    valid.sort(key=lambda x: x[0])
    seen = {}
    deduped = []
    for (f, g, h, node) in valid:
        if node.state not in seen:
            seen[node.state] = True
            deduped.append((f, g, h, node))

    top = []
    for (f, g, h, node) in deduped[:top_n]:
        entry = {
            "g": g, "h": h, "f": f,
            "action_type": node.action[0] if node.action else None,
            "state": _state_dict(problem, node.state),
        }
        top.append(entry)

    return {"count": len(deduped), "top": top}


def _state_dict(problem, state):
    if hasattr(problem, 'state_to_dict'):
        return problem.state_to_dict(state)
    return {"repr": str(state)}


def _fmt_action(action):
    if action is None:
        return None
    a = action[0]
    if a == 'move':      return f"move {action[1]} → {action[2]}"
    if a == 'pick_one':  return f"pick_one {action[1]} ({action[2]} hand)"
    if a == 'pick_two':  return f"pick_two {action[1]}"
    if a == 'put_down':  return f"put_down {action[1]}"
    if a == 'open_door': return f"open_door {action[1]}"
    return str(action)
