"""
Entry point for the Dual-Arm Mobile Robot A* experiments.

Run:  python main.py            (H1, H2, H3 only)
      python main.py --with-h0  (include H0 / UCS — much slower)
"""

import sys

from problems.dual_arm_robot import (
    DualArmRobotProblem,
    env_map, DOOR_CONNECTIONS, OBJECTS, INITIAL_DOORS, INITIAL_ROBOT,
)
from problems.dual_arm_robot.heuristics import REGISTRY as HEURISTICS
from runner import run, print_solution, benchmark
from export import build_visualization


WITH_H0 = '--with-h0' in sys.argv


# ── Problem factory ───────────────────────────────────────────────────────────

def make_problem(heuristic=None, **kwargs) -> DualArmRobotProblem:
    return DualArmRobotProblem(
        env_map, DOOR_CONNECTIONS, OBJECTS, INITIAL_DOORS, INITIAL_ROBOT,
        heuristic=heuristic, **kwargs,
    )


# ── Individual scenario runner ────────────────────────────────────────────────

def run_scenario(label: str, **kwargs) -> None:
    bar = '─' * 70
    print(f"\n{bar}\n  {label}\n{bar}")
    prob            = make_problem(**kwargs)
    result, elapsed = run(prob)
    print_solution(result, elapsed)


# ── Main ──────────────────────────────────────────────────────────────────────

if __name__ == '__main__':

    active = {k: v for k, v in HEURISTICS.items() if k != 'h0' or WITH_H0}

    # ── Individual scenarios ──────────────────────────────────────────────────
    run_scenario("A* + H1  (admissible: relaxed-distance lower bound)",
                 heuristic=HEURISTICS['h1'])

    run_scenario("A* + H2  (non-admissible: H1 + nearest-uncollected penalty)",
                 heuristic=HEURISTICS['h2'])

    run_scenario("A* + H3  (admissible: H1 + door-open lower bound)",
                 heuristic=HEURISTICS['h3'])

    if WITH_H0:
        run_scenario("UCS  (h=0 baseline — pure Dijkstra)",
                     heuristic=HEURISTICS['h0'])

    # ── Heuristic benchmark (A* only) ─────────────────────────────────────────
    benchmark(
        make_problem,
        heuristics=active,
        algorithms=['astar'],
        label="Heuristic Comparison  (A* algorithm)",
    )

    # ── Visualization ─────────────────────────────────────────────────────────
    print("\n" + "─" * 70)
    print("  Generating visualization (A* × all heuristics) ...")
    build_visualization(make_problem, active, output_path="visualization.html")
