"""
Generate visualization.html from A* search traces across multiple heuristics.

Usage
-----
    from export import build_visualization
    build_visualization(make_problem, heuristics, output_path="visualization.html")
"""

import json
import os
import time
from tracer import astar_trace, _fmt_action


_TEMPLATE = os.path.join(os.path.dirname(__file__), "visualization_template.html")

# Human-readable metadata for each heuristic
HEURISTIC_META = {
    'h0': {'name': 'H0 — UCS (h=0)',       'admissible': True,
           'desc': '휴리스틱 없음. A*가 순수 Dijkstra(균일 비용 탐색)로 동작. 기준선.'},
    'h1': {'name': 'H1 — 이완 거리 합',      'admissible': True,
           'desc': '미배달 물체마다 현재 위치→목표까지 최단거리 합산. 허용적(admissible).'},
    'h2': {'name': 'H2 — H1 + 최근접 물체', 'admissible': False,
           'desc': 'H1에 로봇→가장 가까운 미수거 물체 거리 추가. 비허용적(과대 추정 가능).'},
    'h3': {'name': 'H3 — H1 + 문 비용',     'admissible': True,
           'desc': '필요한 닫힌 문마다 최소 개방 비용(2) 추가. 허용적(admissible).'},
}


def build_visualization(make_problem, heuristics: dict, output_path="visualization.html"):
    """
    Run A* with each heuristic, collect traces, write HTML.

    Parameters
    ----------
    make_problem : callable(heuristic=fn) -> Problem
    heuristics   : {name: fn}  e.g. {'h1': h1, 'h2': h2}
    output_path  : destination HTML file
    """
    # Use first problem instance to get env metadata
    env_prob = make_problem()
    env = env_prob.env_meta()

    results = {}
    comparison = []

    for name, fn in heuristics.items():
        print(f"    tracing A* + {name} ...", end="", flush=True)
        t0 = time.time()
        prob = make_problem(heuristic=fn)
        trace, goal = astar_trace(prob)
        elapsed = time.time() - t0
        sol = _solution_steps(prob, goal) if goal else []
        cost = goal.path_cost if goal else None
        print(f"  {len(trace)} expansions, cost={cost}, {elapsed:.2f}s")

        meta = HEURISTIC_META.get(name, {'name': name, 'admissible': None, 'desc': ''})
        results[name] = {
            'name':       meta['name'],
            'admissible': meta['admissible'],
            'desc':       meta['desc'],
            'solution':   sol,
            'trace':      trace,
        }
        comparison.append({
            'heuristic': name,
            'name':      meta['name'],
            'admissible':meta['admissible'],
            'cost':      cost,
            'steps':     len(sol) - 1 if sol else None,
            'explored':  len(trace),
            'time_s':    round(elapsed, 3),
        })

    data = {'env': env, 'heuristics': results, 'comparison': comparison}
    _write_html(data, output_path)
    print(f"  → {output_path}  ({os.path.getsize(output_path)//1024} KB)")


def _solution_steps(problem, goal_node):
    steps = []
    for node in goal_node.path():
        sd = problem.state_to_dict(node.state)
        steps.append({
            'action': _fmt_action(node.action),
            'g':      node.path_cost,
            'h':      problem.h(node),
            **sd,
        })
    return steps


def _write_html(data, output_path):
    with open(_TEMPLATE, encoding="utf-8") as f:
        template = f.read()
    json_str = json.dumps(data, ensure_ascii=False)
    html = template.replace("__TRACE_DATA__", json_str)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write(html)
