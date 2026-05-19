"""
DualArmRobotProblem — AIMA Problem subclass.

State encoding
--------------
  (robot_loc, left_hand, right_hand, obj_locs_tuple, door_states_tuple)

Hand encoding
-------------
  Empty hand stored as '' (not None) so Python can compare tuples safely
  when heapq breaks f-score ties via Node.__lt__.  _dec() converts back
  to None for readability inside action/result logic.

Two-handed objects
------------------
  left_hand == right_hand == obj_name  (both arms occupied by the same object)
"""

import heapq
from search import Problem
from .env import ACTION_COSTS, ROOM_KR as _ROOM_KR, ROOM_POS as _ROOM_POS
from . import heuristics as _H


class DualArmRobotProblem(Problem):

    def __init__(self, graph, door_connections, objects,
                 initial_doors, initial_robot_loc,
                 final_robot_loc=None, heuristic=None):
        self.G         = graph
        self.obj_info  = objects
        self.goal_locs = {o: v['goal'] for o, v in objects.items()}
        self.final_loc = final_robot_loc
        self._hfn      = heuristic if heuristic is not None else _H.h1

        # door name ↔ location-pair lookups
        self._door_of  = {name: pair for pair, name in door_connections.items()}
        self._door_bet = {}
        for (a, b), name in door_connections.items():
            self._door_bet[a, b] = self._door_bet[b, a] = name

        # precompute all-pairs shortest distances (doors treated as open)
        self._dist = {n: self._dijkstra(n) for n in graph.nodes()}

        init_ol = {o: v['start'] for o, v in objects.items()}
        super().__init__(self._enc(initial_robot_loc, None, None, init_ol, initial_doors))

    # ── state encoding ────────────────────────────────────────────────────────

    @staticmethod
    def _enc(loc, lh, rh, ol, ds):
        return (loc, lh or '', rh or '',
                tuple(sorted(ol.items())),
                tuple(sorted(ds.items())))

    @staticmethod
    def _dec(s):
        loc, lh, rh, ol_t, ds_t = s
        return loc, lh or None, rh or None, dict(ol_t), dict(ds_t)

    # ── distance precomputation ───────────────────────────────────────────────

    def _dijkstra(self, src):
        d  = {src: 0}
        pq = [(0, src)]
        while pq:
            c, u = heapq.heappop(pq)
            if c > d.get(u, float('inf')):
                continue
            for v, w in (self.G.get(u) or {}).items():
                nc = c + w
                if nc < d.get(v, float('inf')):
                    d[v] = nc
                    heapq.heappush(pq, (nc, v))
        return d

    def dist(self, a, b):
        return self._dist.get(a, {}).get(b, float('inf'))

    # ── Problem interface ─────────────────────────────────────────────────────

    def actions(self, state):
        loc, lh, rh, ol, ds = self._dec(state)
        acts = []

        # move: only through open doors (or doorless corridors)
        for nb in (self.G.get(loc) or {}):
            door = self._door_bet.get((loc, nb))
            if door is None or ds.get(door) == 'open':
                acts.append(('move', loc, nb))

        # pick up objects at current location (skip already-delivered ones)
        for obj, oloc in ol.items():
            if oloc == loc and oloc != self.goal_locs[obj]:
                h = self.obj_info[obj]['hands']
                if h == 1:
                    if lh is None: acts.append(('pick_one', obj, 'left'))
                    if rh is None: acts.append(('pick_one', obj, 'right'))
                elif h == 2 and lh is None and rh is None:
                    acts.append(('pick_two', obj))

        # put down: one action per distinct held object
        for obj in {lh, rh} - {None}:
            acts.append(('put_down', obj))

        # open door: requires at least one free hand
        for door, dstate in ds.items():
            if dstate == 'closed' and loc in self._door_of[door]:
                if lh is None or rh is None:
                    acts.append(('open_door', door))

        return acts

    def result(self, state, action):
        loc, lh, rh, ol, ds = self._dec(state)
        a = action[0]

        if a == 'move':
            loc = action[2]
        elif a == 'pick_one':
            ol[action[1]] = 'held'
            if action[2] == 'left': lh = action[1]
            else:                   rh = action[1]
        elif a == 'pick_two':
            ol[action[1]] = 'held'
            lh = rh = action[1]
        elif a == 'put_down':
            ol[action[1]] = loc
            if lh == action[1]: lh = None
            if rh == action[1]: rh = None
        elif a == 'open_door':
            ds[action[1]] = 'open'

        return self._enc(loc, lh, rh, ol, ds)

    def path_cost(self, c, s1, action, s2):
        a = action[0]
        if a == 'move':
            return c + (self.G.get(action[1], action[2]) or 1)
        return c + ACTION_COSTS.get(a, 1)

    def goal_test(self, state):
        loc, _, _, ol, _ = self._dec(state)
        return (all(ol[o] == g for o, g in self.goal_locs.items()) and
                (not self.final_loc or loc == self.final_loc))

    def env_meta(self):
        """Return JSON-serialisable description of the environment."""
        rooms = {}
        for node in self.G.nodes():
            x, y = _ROOM_POS.get(node, (0, 0))
            rooms[node] = {"kr": _ROOM_KR.get(node, node), "x": x, "y": y}
        edges = []
        for n in self.G.nodes():
            for nb, w in (self.G.get(n) or {}).items():
                if n < nb:   # avoid duplicates
                    door = self._door_bet.get((n, nb))
                    edges.append({"from": n, "to": nb, "cost": w, "door": door})
        objects = {o: {"emoji": v.get("emoji","?"), "kr": v.get("kr", o),
                       "color": v.get("color","#888"),
                       "start": v["start"], "goal": v["goal"], "hands": v["hands"]}
                   for o, v in self.obj_info.items()}
        goals = self.goal_locs.copy()
        doors = {name: {"rooms": list(pair)}
                 for pair, name in self._door_bet.items()
                 if pair[0] < pair[1]}   # each door appears once
        return {
            "rooms":   rooms,
            "edges":   edges,
            "objects": objects,
            "doors":   doors,
            "goals":   goals,
            "initial": self.state_to_dict(self.initial),
        }

    def state_to_dict(self, state):
        loc, lh, rh, ol, ds = self._dec(state)
        return {
            "robot": loc,
            "lh":    lh,
            "rh":    rh,
            "objs":  ol,
            "doors": ds,
        }

    # ── Heuristic ─────────────────────────────────────────────────────────────

    def h(self, node):
        return self._hfn(self, node)
