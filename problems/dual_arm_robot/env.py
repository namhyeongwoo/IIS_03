"""
Environment definition for the Dual-Arm Mobile Robot problem.

Layout
------
  kitchen ──── main_hall ──── living_room
                   │
              [door_m]
                   │
              east_hall ──── bedroom
                   │
                 study ──[door_s]── storage
"""

from search import UndirectedGraph

env_map = UndirectedGraph(dict(
    kitchen     = dict(main_hall=2),
    living_room = dict(main_hall=3),
    main_hall   = dict(east_hall=3),
    east_hall   = dict(study=2, bedroom=3),
    study       = dict(storage=4),
))

# Doors block movement until explicitly opened.
# Key: (loc_a, loc_b), Value: door name
DOOR_CONNECTIONS = {
    ('main_hall', 'east_hall'): 'door_m',
    ('study',     'storage'):   'door_s',
}

ROOM_KR = {
    'kitchen':     '주방',
    'main_hall':   '중앙복도',
    'living_room': '거실',
    'east_hall':   '동쪽복도',
    'study':       '서재',
    'bedroom':     '침실',
    'storage':     '창고',
}

# Room positions for SVG layout (pixels, 900×550 viewport)
ROOM_POS = {
    'kitchen':     (130, 200),
    'main_hall':   (380, 310),
    'living_room': (130, 440),
    'east_hall':   (640, 310),
    'study':       (800, 160),
    'bedroom':     (800, 460),
    'storage':     (570, 150),
}

# object → {start, goal, hands, emoji, kr, color}
OBJECTS = {
    'cup':    {'start': 'kitchen',     'goal': 'bedroom',  'hands': 1,
               'emoji': '🥤', 'kr': '컵',     'color': '#58a6ff'},
    'book':   {'start': 'living_room', 'goal': 'study',    'hands': 1,
               'emoji': '📗', 'kr': '책',     'color': '#3fb950'},
    'laptop': {'start': 'bedroom',     'goal': 'kitchen',  'hands': 1,
               'emoji': '💻', 'kr': '노트북', 'color': '#ffa657'},
    'box':    {'start': 'study',       'goal': 'storage',  'hands': 2,
               'emoji': '📦', 'kr': '상자',   'color': '#d2a8ff'},
}

INITIAL_DOORS = {'door_m': 'closed', 'door_s': 'closed'}
INITIAL_ROBOT = 'main_hall'

ACTION_COSTS = {'pick_one': 1, 'pick_two': 2, 'put_down': 1, 'open_door': 2}
# move cost = actual edge weight from env_map
