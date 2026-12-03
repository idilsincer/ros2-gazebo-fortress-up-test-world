"""Static checks of the generated maze assets (no simulator required)."""

import os
import xml.etree.ElementTree as ET

HERE = os.path.dirname(__file__)
ROOT = os.path.abspath(os.path.join(HERE, '..'))
WORLDS = os.path.join(ROOT, 'worlds')


def load_metadata():
    import yaml
    with open(os.path.join(ROOT, 'config', 'maze_metadata.yaml')) as handle:
        return yaml.safe_load(handle)


def test_metadata_constraints():
    data = load_metadata()
    assert set(data) == {'a', 'b'}
    for maze, info in data.items():
        assert info['shortest_path_m'] >= 15.0, maze
        assert info['turns'] >= 4, maze
        assert len(info['dead_ends']) >= 2, maze
        assert info['cycles'] >= 1, maze
        assert info['corridor_width_m'] >= 1.0, maze
        assert info['corridor_width_m'] <= 3.0, maze


def test_all_worlds_exist_and_are_well_formed():
    for name in ('maze_a', 'maze_a_dim', 'maze_b', 'maze_b_dim'):
        path = os.path.join(WORLDS, name + '.sdf')
        assert os.path.isfile(path), path
        world = ET.parse(path).getroot().find('world')
        models = world.findall('model')
        names = [m.get('name') for m in models]
        # Exactly one real red target, two distractors.
        assert names.count('red_target') == 1
        assert names.count('distractor_near_red') == 1
        assert names.count('distractor_blue') == 1
        # Walls have both visual and collision geometry and cover the
        # sensor height band (camera at 1.08 m).
        walls = [m for m in models if m.get('name', '').startswith('wall_')]
        assert len(walls) > 10
        for wall in walls:
            link = wall.find('link')
            assert link.find('collision/geometry/box') is not None
            assert link.find('visual/geometry/box') is not None
            pose = [float(v) for v in wall.find('pose').text.split()]
            size = [float(v) for v in
                    link.find('collision/geometry/box/size').text.split()]
            assert pose[2] + size[2] / 2.0 >= 1.2
        # The near-red distractor must be visibly red-ish but not pure red.
        for model in models:
            if model.get('name') == 'distractor_near_red':
                diffuse = model.find(
                    'link/visual/material/diffuse').text.split()
                rgb = [float(v) for v in diffuse[:3]]
                assert rgb[0] > 3 * max(rgb[1], rgb[2])


def test_plan_ascii_markers():
    for maze in ('a', 'b'):
        path = os.path.join(WORLDS, f'maze_{maze}_plan.txt')
        with open(path) as handle:
            plan = handle.read()
        for marker in ('S', 'T', 'n', 'b'):
            assert marker in plan, (maze, marker)
        # 7 columns, 8 wall rows.
        lines = [line for line in plan.splitlines() if line.strip()]
        assert len(lines) == 15


def test_sdf_passages_match_plan():
    """Check the simulated wall boxes against every internal ASCII-plan edge."""
    for maze in ('a', 'b'):
        with open(os.path.join(WORLDS, f'maze_{maze}_plan.txt')) as handle:
            plan = handle.read().splitlines()
        for suffix in ('', '_dim'):
            world = ET.parse(os.path.join(WORLDS, f'maze_{maze}{suffix}.sdf'))
            walls = []
            for model in world.findall('.//world/model'):
                if model.get('name').startswith('wall_'):
                    x, y, *_ = map(float, model.findtext('pose').split())
                    w, h, _ = map(float, model.findtext(
                        'link/collision/geometry/box/size').split())
                    walls.append((x, y, w / 2, h / 2))
            def blocked(px, py):
                return any(abs(px - x) <= w and abs(py - y) <= h
                           for x, y, w, h in walls)
            for j in range(7):
                for i in range(7):
                    x, y = -6 + 2 * i, -6 + 2 * j
                    row, col = 13 - 2 * j, 2 + 4 * i
                    if i < 6:
                        assert blocked(x + 1, y) == (plan[row][col + 2] == '|')
                    if j < 6:
                        assert blocked(x, y + 1) == (plan[row - 1][col] == '-')


def test_vehicle_geometry_and_sensor_origins():
    from math import isclose, pi
    model = ET.parse(os.path.join(ROOT, 'models/auv/model.sdf'))
    urdf = ET.parse(os.path.join(ROOT, 'models/auv.urdf'))
    link = model.find('model/link')
    hull = link.find("visual[@name='pressure_hull']")
    assert isclose(float(hull.findtext('pose').split()[4]), pi / 2)
    for sensor in ('lidar', 'camera', 'imu'):
        origin = link.findtext(f"sensor[@name='{sensor}']/pose").split()[:3]
        joint = urdf.find(f"joint[@name='{sensor}_joint']/origin")
        assert list(map(float, origin)) == list(map(float, joint.get('xyz').split()))
    length, width, height = map(float, link.findtext(
        'collision/geometry/box/size').split())
    assert length > max(width, height) and 2 * length <= 1.8
    contact = link.find("sensor[@name='contact']/contact")
    assert contact.findtext('collision') == link.find('collision').get('name')
    assert contact.findtext('topic') == '/sensors/contact'
