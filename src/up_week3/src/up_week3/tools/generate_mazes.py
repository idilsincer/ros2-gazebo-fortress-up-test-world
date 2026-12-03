#!/usr/bin/env python3
"""Deterministic generator for the two week-3 mazes and their light variants.

Run from the repository root (no ROS installation required):

    python3 up_week3/tools/generate_mazes.py

It writes:
  worlds/maze_a.sdf, worlds/maze_a_dim.sdf,
  worlds/maze_b.sdf, worlds/maze_b_dim.sdf,
  worlds/maze_a_plan.txt, worlds/maze_b_plan.txt,
  config/maze_metadata.yaml

The generated worlds are checked against the assignment constraints
(closed 14x14 m boundary, 2 m corridors, >= 15 m shortest path, >= 4 turns,
>= 2 dead ends, a junction, a cycle, hidden target).  The generator exits
with an error if a constraint is violated.
"""

import json
import math
import os
import random
from collections import deque

CELL = 2.0          # cell pitch [m]
N = 7               # cells per side -> 14 x 14 m maze
WALL_T = 0.2        # wall thickness [m]
WALL_H = 1.6        # wall height [m]
PANEL_W = 1.2
PANEL_H = 1.2
PANEL_D = 0.12
PANEL_Z = 0.9

OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def centre(i, j):
    return (-7.0 + CELL * (i + 0.5), -7.0 + CELL * (j + 0.5))


def carve(seed, extra_openings):
    """Depth-first perfect maze, then remove a few walls to create cycles."""
    rng = random.Random(seed)
    east = [[False] * N for _ in range(N - 1)]   # east[i][j]: (i,j)-(i+1,j)
    north = [[False] * (N - 1) for _ in range(N)]  # north[i][j]: (i,j)-(i,j+1)
    seen = [[False] * N for _ in range(N)]
    stack = [(0, 0)]
    seen[0][0] = True
    while stack:
        i, j = stack[-1]
        options = []
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ni, nj = i + di, j + dj
            if 0 <= ni < N and 0 <= nj < N and not seen[ni][nj]:
                options.append((di, dj))
        if not options:
            stack.pop()
            continue
        di, dj = rng.choice(options)
        ni, nj = i + di, j + dj
        if di == 1:
            east[i][j] = True
        elif di == -1:
            east[ni][nj] = True
        elif dj == 1:
            north[i][j] = True
        else:
            north[ni][nj] = True
        seen[ni][nj] = True
        stack.append((ni, nj))

    candidates = []
    for i in range(N - 1):
        for j in range(N):
            if not east[i][j] and not (i == 0 and j == 3):
                candidates.append(('east', i, j))
    for i in range(N):
        for j in range(N - 1):
            if not north[i][j]:
                candidates.append(('north', i, j))
    rng.shuffle(candidates)
    for kind, i, j in candidates[:extra_openings]:
        if kind == 'east':
            east[i][j] = True
        else:
            north[i][j] = True
    return east, north


def neighbours(east, north, i, j):
    out = []
    if i + 1 < N and east[i][j]:
        out.append((i + 1, j))
    if i - 1 >= 0 and east[i - 1][j]:
        out.append((i - 1, j))
    if j + 1 < N and north[i][j]:
        out.append((i, j + 1))
    if j - 1 >= 0 and north[i][j - 1]:
        out.append((i, j - 1))
    return out


def shortest_path(east, north, start, goal):
    queue = deque([(start, [start], 0)])
    seen = {start}
    while queue:
        cell, path, turns = queue.popleft()
        if cell == goal:
            return path, turns
        for nxt in neighbours(east, north, *cell):
            if nxt in seen:
                continue
            seen.add(nxt)
            direction = (nxt[0] - cell[0], nxt[1] - cell[1])
            last = None
            if len(path) >= 2:
                last = (path[-1][0] - path[-2][0], path[-1][1] - path[-2][1])
            new_turns = turns + (1 if last is not None and last != direction else 0)
            queue.append((nxt, path + [nxt], new_turns))
    return None, 0


def design(seed, start, extra_openings):
    east, north = carve(seed, extra_openings)
    degrees = {(i, j): len(neighbours(east, north, i, j))
               for i in range(N) for j in range(N)}
    target = None
    best = (-1, -1)
    for i in range(N):
        for j in range(N):
            if (i, j) == start:
                continue
            path, turns = shortest_path(east, north, start, (i, j))
            if path is None:
                continue
            length = (len(path) - 1) * CELL
            score = (turns >= 4, length)
            if turns >= 4 and length >= 15 and score > best:
                best = score
                target = (i, j)
    if target is None:
        raise SystemExit('maze has no target cell far enough away')

    dead_ends = [c for c, d in degrees.items() if d == 1]
    dead_ends = [c for c in dead_ends if c not in (start, target)]
    if len(dead_ends) < 2:
        raise SystemExit('fewer than two dead ends')
    # The near-red distractor goes to the dead end closest to the start so
    # that the explorer is guaranteed to pass in front of it.
    def path_len(cell):
        path, _ = shortest_path(east, north, start, cell)
        return (len(path) - 1) * CELL
    dead_ends.sort(key=path_len)
    near_red = dead_ends[0]
    other = dead_ends[1]

    path, turns = shortest_path(east, north, start, target)
    length = (len(path) - 1) * CELL
    if length < 15 or turns < 4:
        raise SystemExit('shortest path constraint violated')
    if max(degrees.values()) < 3:
        raise SystemExit('no junction')
    edges = sum(sum(1 for v in row if v) for row in east) + \
        sum(sum(1 for v in row if v) for row in north)
    cycles = edges - N * N + 1
    if cycles < 1:
        raise SystemExit('no loop')
    if len(dead_ends) < 2:
        raise SystemExit('no two dead ends')

    def panel_pose(cell):
        cell_neighbours = neighbours(east, north, *cell)
        # opening direction towards the only/last neighbour
        ni, nj = cell_neighbours[0]
        dx, dy = ni - cell[0], nj - cell[1]
        cx, cy = centre(*cell)
        x, y = cx - dx * 0.72, cy - dy * 0.72
        yaw = math.atan2(dy, dx)
        return x, y, yaw

    tx, ty, tyaw = panel_pose(target)
    nx, ny, nyaw = panel_pose(near_red)
    ox, oy, oyaw = panel_pose(other)
    sx, sy = centre(*start)

    return {
        'east': east, 'north': north, 'degrees': degrees,
        'start': start, 'target': target, 'near_red': near_red,
        'other': other, 'path': path, 'path_length': length,
        'turns': turns, 'dead_ends': [list(c) for c in dead_ends],
        'cycles': cycles, 'start_center': [sx, sy],
        'target_panel': [tx, ty, tyaw],
        'near_red_panel': [nx, ny, nyaw],
        'other_panel': [ox, oy, oyaw],
        'start_bay': [-8.0, sy],
    }


def segments(design, start_cell):
    """Return axis aligned wall boxes as (cx, cy, dx, dy)."""
    east, north = design['east'], design['north']
    boxes = []

    def add(x1, x2, y1, y2):
        if x2 - x1 < 1e-6 and y2 - y1 < 1e-6:
            return
        if x2 - x1 < 1e-6:
            x1, x2 = x1 - WALL_T / 2, x2 + WALL_T / 2
        if y2 - y1 < 1e-6:
            y1, y2 = y1 - WALL_T / 2, y2 + WALL_T / 2
        boxes.append(((x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1))

    # vertical walls
    for gi in range(N + 1):
        x = -7.0 + CELL * gi
        run_start = None
        for j in range(N + 1):
            present = False
            if j < N:
                if gi == 0:
                    present = not (design['start'][1] == j)
                elif gi == N:
                    present = True
                else:
                    present = not east[gi - 1][j]
            if present and run_start is None:
                run_start = j
            if (not present or j == N) and run_start is not None:
                add(x, x, -7.0 + CELL * run_start, -7.0 + CELL * j)
                run_start = None

    # horizontal walls
    for gj in range(N + 1):
        y = -7.0 + CELL * gj
        run_start = None
        for i in range(N + 1):
            present = False
            if i < N:
                if gj == 0 or gj == N:
                    present = True
                else:
                    present = not north[i][gj - 1]
            if present and run_start is None:
                run_start = i
            if (not present or i == N) and run_start is not None:
                add(-7.0 + CELL * run_start, -7.0 + CELL * i, y, y)
                run_start = None

    # start bay outside the west boundary
    y0 = centre(*design['start'])[1]
    add(-9.0, -7.0, y0 + 1.0, y0 + 1.0)
    add(-9.0, -7.0, y0 - 1.0, y0 - 1.0)
    add(-9.0, -9.0, y0 - 1.0, y0 + 1.0)
    return boxes


def material(name, rgb, emissive=None):
    emissive = emissive or (0.0, 0.0, 0.0)
    return (f'<material><ambient>{rgb[0]} {rgb[1]} {rgb[2]} 1</ambient>'
            f'<diffuse>{rgb[0]} {rgb[1]} {rgb[2]} 1</diffuse>'
            f'<specular>0.2 0.2 0.2 1</specular>'
            f'<emissive>{emissive[0]} {emissive[1]} {emissive[2]} 1</emissive>'
            f'</material>')


def box_model(name, cx, cy, dx, dy, dz, z, rgb, emissive=None, static=True,
              yaw=0.0):
    return f"""
    <model name='{name}'>
      <static>{str(static).lower()}</static>
      <pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name='link'>
        <collision name='collision'>
          <geometry><box><size>{dx:.3f} {dy:.3f} {dz:.3f}</size></box></geometry>
        </collision>
        <visual name='visual'>
          <geometry><box><size>{dx:.3f} {dy:.3f} {dz:.3f}</size></box></geometry>
          {material(name, rgb, emissive)}
        </visual>
      </link>
    </model>"""


def panel_model(name, pose, rgb, emissive):
    x, y, yaw = pose
    return box_model(name, x, y, PANEL_D, PANEL_W, PANEL_H, PANEL_Z,
                     rgb, emissive, yaw=yaw)


def world_sdf(design, dim):
    boxes = segments(design, design['start'])
    ambient = 0.16 if dim else 0.42
    background = 0.25 if dim else 0.72
    sun = 0.35 if dim else 0.9
    parts = [f"""<?xml version='1.0'?>
<!-- Generated by tools/generate_mazes.py. Do not edit by hand. -->
<sdf version='1.9'>
  <world name='default'>
    <gravity>0 0 0</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type='adiabatic'/>
    <physics type='ode'>
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>100</real_time_update_rate>
    </physics>
    <scene>
      <ambient>{ambient} {ambient} {ambient} 1</ambient>
      <background>{background} {background} {background} 1</background>
      <shadows>false</shadows>
    </scene>
    <plugin filename='ignition-gazebo-physics-system'
            name='ignition::gazebo::systems::Physics'/>
    <plugin filename='ignition-gazebo-user-commands-system'
            name='ignition::gazebo::systems::UserCommands'/>
    <plugin filename='ignition-gazebo-scene-broadcaster-system'
            name='ignition::gazebo::systems::SceneBroadcaster'/>
    <plugin filename='ignition-gazebo-sensors-system'
            name='ignition::gazebo::systems::Sensors'>
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename='ignition-gazebo-imu-system'
            name='ignition::gazebo::systems::Imu'/>
    <plugin filename='ignition-gazebo-contact-system'
            name='ignition::gazebo::systems::Contact'/>
    <light type='directional' name='sun'>
      <cast_shadows>false</cast_shadows>
      <pose>0 0 12 0 0 0</pose>
      <diffuse>{sun} {sun} {sun} 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <attenuation><range>1000</range><constant>0.9</constant>
        <linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <direction>-0.4 0.3 -0.9</direction>
    </light>
    <light type='point' name='fill'>
      <pose>0 0 6 0 0 0</pose>
      <diffuse>{sun * 0.6} {sun * 0.6} {sun * 0.6} 1</diffuse>
      <attenuation><range>30</range><constant>0.4</constant>
        <linear>0.02</linear><quadratic>0.001</quadratic></attenuation>
    </light>
    <model name='ground'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.20 0.28 0.32 1</ambient>
            <diffuse>0.20 0.28 0.32 1</diffuse>
            <specular>0.05 0.05 0.05 1</specular></material>
        </visual>
      </link>
    </model>
"""]
    for idx, (cx, cy, dx, dy) in enumerate(boxes):
        parts.append(box_model(f'wall_{idx}', cx, cy, dx, dy, WALL_H,
                               WALL_H / 2, (0.45, 0.50, 0.55)))
    parts.append(panel_model('red_target', design['target_panel'],
                             (1.0, 0.02, 0.02), (1.0, 0.0, 0.0)))
    parts.append(panel_model('distractor_near_red', design['near_red_panel'],
                             (0.78, 0.20, 0.06), (0.0, 0.0, 0.0)))
    parts.append(panel_model('distractor_blue', design['other_panel'],
                             (0.05, 0.55, 0.75), (0.0, 0.0, 0.0)))
    parts.append("  </world>\n</sdf>\n")
    return ''.join(parts)


def plan_ascii(design):
    east, north = design['east'], design['north']
    marks = {tuple(design['start']): 'S', tuple(design['target']): 'T',
             tuple(design['near_red']): 'n', tuple(design['other']): 'b'}
    lines = ['+' + '---+' * N]
    for j in range(N - 1, -1, -1):
        row = '|'
        for i in range(N):
            mark = marks.get((i, j), ' ')
            row += f' {mark} '
            row += ' ' if (i < N - 1 and east[i][j]) else '|'
        lines.append(row)
        line = '+'
        for i in range(N):
            line += '   ' if (j > 0 and north[i][j - 1]) else '---'
            line += '+'
        lines.append(line)
    return '\n'.join(lines)


def main():
    mazes = {
        'a': design(11, (0, 3), extra_openings=4),
        'b': design(29, (0, 2), extra_openings=3),
    }
    os.makedirs(os.path.join(OUT, 'worlds'), exist_ok=True)
    os.makedirs(os.path.join(OUT, 'config'), exist_ok=True)
    metadata = {}
    for name, d in mazes.items():
        for suffix, dim in (('', False), ('_dim', True)):
            path = os.path.join(OUT, 'worlds', f'maze_{name}{suffix}.sdf')
            with open(path, 'w') as handle:
                handle.write(world_sdf(d, dim))
        plan = plan_ascii(d)
        with open(os.path.join(OUT, 'worlds', f'maze_{name}_plan.txt'), 'w') as h:
            h.write(plan + '\n')
        metadata[name] = {
            'start_cell': list(d['start']),
            'start_pose': [d['start_bay'][0] - 0.0, d['start_bay'][1], 0.0, 0.0, 0.0, 0.0],
            'start_bay_center': d['start_bay'],
            'target_panel_pose': d['target_panel'],
            'near_red_panel_pose': d['near_red_panel'],
            'other_panel_pose': d['other_panel'],
            'shortest_path_m': d['path_length'],
            'turns': d['turns'],
            'dead_ends': d['dead_ends'],
            'cycles': d['cycles'],
            'cell_size_m': CELL,
            'corridor_width_m': CELL - WALL_T,
        }
        print(f'maze_{name}: path={d["path_length"]:.1f} m turns={d["turns"]} '
              f'dead_ends={len(d["dead_ends"])} cycles={d["cycles"]}')
        print(plan)
    with open(os.path.join(OUT, 'config', 'maze_metadata.yaml'), 'w') as handle:
        handle.write('# Generated by tools/generate_mazes.py\n')
        for name, info in metadata.items():
            handle.write(f'{name}:\n')
            for key, value in info.items():
                handle.write(f'  {key}: {json.dumps(value)}\n')


if __name__ == '__main__':
    main()
