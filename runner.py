"""
Helpers for running and reporting search experiments.

  run(problem, algorithm)             → (node | None, elapsed_seconds)
  print_solution(node, elapsed)       → formatted step-by-step output
  benchmark(make_problem, heuristics) → printed comparison table
"""

import time
import algorithms as A


# ── Core solver ───────────────────────────────────────────────────────────────

def run(problem, algorithm: str = 'astar') -> tuple:
    """Return (solution_node_or_None, elapsed_seconds)."""
    t0 = time.time()
    result = A.solve(problem, algorithm)
    return result, time.time() - t0


# ── Solution printer ──────────────────────────────────────────────────────────

def _fmt_action(action) -> str:
    a = action[0]
    if a == 'move':      return f"move        {action[1]} → {action[2]}"
    if a == 'pick_one':  return f"pick_one    {action[1]} ({action[2]} hand)"
    if a == 'pick_two':  return f"pick_two    {action[1]}"
    if a == 'put_down':  return f"put_down    {action[1]}"
    if a == 'open_door': return f"open_door   {action[1]}"
    return str(action)


def print_solution(result, elapsed=None) -> None:
    if result is None:
        print("  No solution found.\n")
        return

    path   = result.path()
    suffix = f"  [{elapsed:.3f}s]" if elapsed is not None else ""
    print(f"  Cost={result.path_cost:.1f}  Steps={len(path)-1}{suffix}\n")

    for i, node in enumerate(path):
        loc, lh, rh, _, _ = node.state
        hands = f"L={str(lh or '–'):12s}  R={str(rh or '–')}"
        if i == 0:
            print(f"    {'init':>4}  {'(initial state)':32s}  {loc:20s}  {hands}")
        else:
            print(f"    {i:>4}  {_fmt_action(node.action):32s}  {loc:20s}  {hands}")

    final_ol = dict(path[-1].state[3])
    print(f"\n  Object locations at goal: {final_ol}\n")


# ── Benchmark ─────────────────────────────────────────────────────────────────

def benchmark(
    make_problem,
    heuristics: dict,
    algorithms=None,
    label: str = "",
) -> list[dict]:
    """
    Run every (algorithm, heuristic) combination and print a comparison table.

    Parameters
    ----------
    make_problem : callable(heuristic=fn) -> Problem
    heuristics   : {name: fn} — heuristic functions to compare
    algorithms   : list of names from algorithms.REGISTRY; default = all
    label        : optional section heading

    Returns
    -------
    List of result dicts with keys: algorithm, heuristic, cost, steps, time.
    """
    algo_names = algorithms or list(A.REGISTRY)
    bar = '─' * 62

    if label:
        print(f"\n{bar}\n  {label}\n{bar}")

    print(f"  {'Algorithm':<10} {'Heuristic':<10} {'Cost':>8} {'Steps':>6} {'Time':>9}")
    print(f"  {'-'*10} {'-'*10} {'-'*8} {'-'*6} {'-'*9}")

    rows = []
    for algo in algo_names:
        for h_name, h_fn in heuristics.items():
            prob = make_problem(heuristic=h_fn)
            t0   = time.time()
            try:
                result  = A.solve(prob, algo)
                elapsed = time.time() - t0
                if result:
                    cost  = result.path_cost
                    steps = len(result.path()) - 1
                    print(f"  {algo:<10} {h_name:<10} {cost:>8.1f} {steps:>6} {elapsed:>8.3f}s")
                else:
                    print(f"  {algo:<10} {h_name:<10} {'—':>8} {'—':>6} {elapsed:>8.3f}s")
                    cost = steps = None
            except Exception as exc:
                elapsed = time.time() - t0
                print(f"  {algo:<10} {h_name:<10} {'ERR':>8} {'':>6} {elapsed:>8.3f}s  ({exc})")
                cost = steps = None

            rows.append(dict(algorithm=algo, heuristic=h_name,
                             cost=cost, steps=steps, time=elapsed))

    print()
    return rows
