"""Freeze the experiment inputs, independently of subsequent workspace edits."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from PIL import Image
import yaml

from metrics import collision_boxes


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def rasterize(boxes, shape, origin, resolution):
    """Sample SDF boxes at cell centers and convert map Y to image rows."""
    height, width = shape
    x = origin[0] + (np.arange(width) + .5) * resolution
    y = origin[1] + (np.arange(height) + .5) * resolution
    grid = np.full(shape, 254, dtype=np.uint8)
    for (cx, cy), (rx, ry) in boxes:
        grid[np.ix_(np.abs(y - cy) <= ry + 1e-9, np.abs(x - cx) <= rx + 1e-9)] = 0
    return grid[::-1]


def prepare_map(folder):
    """Keep the GPL originals alongside the new Nav2 map in a fresh snapshot."""
    name = folder.name
    path = folder / (name + '.map.yaml')
    spec = yaml.safe_load(path.read_text())
    if (spec['image'] != name + '.pgm' or spec['resolution'] != .1 or
            spec['origin'][2] != 0 or spec['negate'] != 0 or spec['mode'] != 'trinary'):
        raise ValueError(f'Unexpected source map: {path}')
    boxes = collision_boxes(folder / (name + '.sdf'))
    with Image.open(folder / spec['image']) as image:
        shape = image.height, image.width
        if not np.array_equal(image, rasterize(boxes, shape, spec['origin'], spec['resolution'])):
            raise ValueError(f'PGM and SDF disagree: {path}')
    shutil.copyfile(path, folder / (name + '.source.yaml'))
    # Render at 2.5 cm from the original box geometry for finer localization.
    factor = 4
    spec['resolution'] /= factor
    spec['image'] = name + '.nav.pgm'
    grid = rasterize(boxes, (shape[0]*factor, shape[1]*factor), spec['origin'], spec['resolution'])
    Image.fromarray(grid).save(folder / spec['image'])
    path.write_text(yaml.safe_dump(spec, sort_keys=False))


def prepare(root, gpl, *, lpc840=False):
    files = root / 'manifest.json'
    if lpc840:
        profile = Path(get_package_share_directory('robot_aplus_navigation')) / 'config/lpc840'
        if not (profile / 'nav2_params.yaml').is_file():
            raise FileNotFoundError(profile / 'nav2_params.yaml')
    if files.exists():
        for file, checksum in json.loads(files.read_text()).items():
            if digest(root / file) != checksum:
                raise ValueError(f'Changed input {file}')
        if lpc840:
            for source in profile.rglob('*.yaml'):
                target = root / 'config' / source.relative_to(profile)
                if yaml.safe_load(target.read_text()) != yaml.safe_load(source.read_text()):
                    raise ValueError(f'LPC 840 profile differs from saved input {target}')
        return
    if (root / 'raw').exists():
        raise RuntimeError('Missing manifest for existing experiment')
    root.mkdir(parents=True, exist_ok=True)
    nav = Path(get_package_share_directory('robot_aplus_navigation'))
    sim = Path(get_package_share_directory('robot_aplus_simulation'))
    shutil.copytree(nav / 'config', root / 'config', dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('lpc840'))
    if lpc840:
        shutil.copytree(profile, root / 'config', dirs_exist_ok=True)
    # Only the benchmark supplies a finite-covariance pose through SetInitialPose.
    # Avoid a first automatic reset followed by a second reset while TF is lagging.
    params = root / 'config/nav2_params.yaml'
    config = yaml.safe_load(params.read_text())
    config['amcl']['ros__parameters']['set_initial_pose'] = False
    params.write_text(yaml.safe_dump(config, sort_keys=False))
    shutil.copyfile(nav / 'launch/navigation.launch.py', root / 'navigation.launch.py')
    desc = subprocess.check_output(['xacro', sim / 'urdf/lpc_simulation.urdf.xacro'])
    (root / 'robot.urdf').write_bytes(desc)
    robot = ET.fromstring(subprocess.check_output(['gz', 'sdf', '-p', root / 'robot.urdf']))
    i = 0
    for link in robot.iter('link'):
        for collision in link.findall('collision'):
            sensor = ET.SubElement(link, 'sensor', name=f'bench_contact_{i}', type='contact')
            ET.SubElement(sensor, 'always_on').text = 'true'
            ET.SubElement(sensor, 'topic').text = f'/bench/contact_{i:02}'
            contact = ET.SubElement(sensor, 'contact')
            ET.SubElement(contact, 'topic').text = f'/bench/contact_{i:02}'
            ET.SubElement(contact, 'collision').text = collision.get('name')
            i += 1
    if i != 11:
        raise ValueError('Robot geometry has changed')
    ET.ElementTree(robot).write(root / 'instrumented.sdf')
    # The stock launch resolves controller profiles via package share. Pin this copy.
    launch = root / 'navigation.launch.py'
    old = "navigation_share / 'config' / 'controllers'"
    if old not in launch.read_text():
        raise ValueError('Unknown launch version')
    launch.write_text(launch.read_text().replace(old, "Path(__file__).parent / 'config/controllers'"))
    with (gpl / 'metrics/routes.csv').open() as f:
        routes = [r for r in csv.DictReader(f) if r['split'] == 'test' or
                  (r['world'].endswith('_validation_00') and
                   r['case'] in ('route_01', 'route_02', 'route_08'))]
    if len(routes) != 289 or sum(r['split'] == 'test' for r in routes) != 280:
        raise ValueError('Unexpected split')
    seen = set()
    with (gpl / 'worlds.csv').open() as f:
        worlds = {r['world']: r for r in csv.DictReader(f)}
    for name in sorted({r['world'] for r in routes}):
        src = gpl / 'inputs' / name.split('_')[0] / name
        dest = root / 'inputs' / name
        shutil.copytree(src, dest, dirs_exist_ok=True)
        image = digest(dest / (name + '.pgm'))
        if (image in seen or image != worlds[name]['map_sha256'] or
                digest(dest / (name + '.sdf')) != worlds[name]['sdf_sha256']):
            raise ValueError(name)
        seen.add(image)
        prepare_map(dest)
        cases = yaml.safe_load((dest / 'cases.yaml').read_text())['cases']
        for r in routes:
            if r['world'] == name:
                case = next(c for c in cases if c['name'] == r['case'])
                for field in ('start', 'goal'):
                    if case[field] != [float(r[field + '_' + axis]) for axis in 'xy']:
                        raise ValueError(r)
    (root / 'routes.json').write_text(json.dumps(routes, indent=2))
    keep = ['robot.urdf', 'instrumented.sdf', 'navigation.launch.py', 'routes.json']
    paths = [root / f for f in keep]
    for directory in ['config', 'inputs']:
        paths.extend(p for p in (root / directory).rglob('*') if p.is_file())
    files.write_text(json.dumps({str(p.relative_to(root)): digest(p) for p in paths}, indent=2))
