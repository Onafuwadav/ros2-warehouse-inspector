# Helpers shared by the eval/ scripts: repo paths, config files, run folders and results files

import csv
import datetime as dt
import json
import pathlib
import subprocess

import yaml

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
RESULTS_DIR = REPO_ROOT / 'results'
RUNS_DIR = REPO_ROOT / 'eval' / 'runs'
CONFIG_DIR = REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_bringup' / 'config'
MARKERS = CONFIG_DIR / 'warehouse_markers.yaml'
WAYPOINTS = CONFIG_DIR / 'inspection_waypoints.yaml'
CAMERA = CONFIG_DIR / 'inspection_camera.yaml'
STOCK = CONFIG_DIR / 'stock.yaml'
BOX_SLOTS = CONFIG_DIR / 'box_slots.yaml'


# return current commit so result can be traced back, with -dirty if any code differs from it
def git_sha(repo: pathlib.Path = REPO_ROOT) -> str:
    try:
        out = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=repo,
                             capture_output=True, text=True, check=True)
        # The files the eval scripts write must not mark the next script's result as dirty
        dirty = subprocess.run(
            ['git', 'status', '--porcelain', '--', '.', ':!results', ':!README.md'], cwd=repo,
            capture_output=True, text=True, check=True).stdout.strip()
        return out.stdout.strip() + ('-dirty' if dirty else '')
    except (OSError, subprocess.CalledProcessError):
        return 'unknown'


# results file metadata
def metadata(script: str, runs: list) -> dict:
    return {
        'script': rel(script),
        'git_sha': git_sha(),
        'generated_utc': dt.datetime.now(dt.UTC).isoformat(timespec='seconds'),
        'environment': 'simulation',
        'runs': [rel(r) for r in runs],
    }


# marker settings and ground truth (dictionary, marker_size_m, spawn_pose, markers)
def load_markers(path: pathlib.Path = MARKERS) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


# robot spawn pose in the world frame as {x, y, yaw}
def load_spawn_pose(path: pathlib.Path = MARKERS) -> dict:
    return load_markers(path)['spawn_pose']


# inspection camera settings (mount, image, marker detection limits, focus_threshold)
def load_camera(path: pathlib.Path = CAMERA) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


# inspection waypoints in the map frame, in patrol order
def load_waypoints(path: pathlib.Path = WAYPOINTS) -> list:
    with open(path) as f:
        return yaml.safe_load(f)['waypoints']


# boxes in the simulation: size_m, colours and where each box starts
def load_stock(path: pathlib.Path = STOCK) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


# station -> box centres [x, y, z] of its slots in the world frame (m)
def load_slots(path: pathlib.Path = BOX_SLOTS) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


# reads a CSV from a run folder as list of dicts
def read_csv(path: pathlib.Path) -> list:
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


# write results to json and csv
def write_result(name: str, meta: dict, metrics: dict, rows: list | None = None) -> pathlib.Path:
    RESULTS_DIR.mkdir(exist_ok=True)
    out = RESULTS_DIR / f'{name}.json'
    with open(out, 'w') as f:
        json.dump({'meta': meta, 'metrics': metrics}, f, indent=2)
        f.write('\n')
    table = RESULTS_DIR / f'{name}.csv'
    if rows:
        with open(table, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
    else:
        # Rows of an earlier result would no longer match the json
        table.unlink(missing_ok=True)
    return out


# run folders in name order whose table (a CSV name without its ending) has rows, empty ones reported
def runs_with(table: str, prefix: str = '', runs_dir: pathlib.Path = RUNS_DIR) -> list:
    runs = []
    for run in sorted(runs_dir.glob(f'{prefix}*')):
        # Left by run_laps.sh and run_deliveries.py when a run did not finish
        if run.name.startswith('unfinished_'):
            continue
        path = run / f'{table}.csv'
        if path.exists() and read_csv(path):
            runs.append(run)
        elif path.exists():
            print(f'skipped {run.name}, no rows in {path.name}')
    return runs


# the n run folders whose table was written last, in name order
# Raises ValueError if n is below 1
def latest_runs(n: int, table: str, prefix: str = '',
                runs_dir: pathlib.Path = RUNS_DIR) -> list:
    if n < 1:
        raise ValueError(f'number of runs must be at least 1, got {n}')
    runs = runs_with(table, prefix, runs_dir)
    newest = sorted(runs, key=lambda run: (run / f'{table}.csv').stat().st_mtime_ns)[-n:]
    return sorted(newest)


# message header -> its stamp in s
def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


# path -> text relative to the repo root, or only its last part if it is outside the repo
def rel(path) -> str:
    path = pathlib.Path(path).resolve()
    return str(path.relative_to(REPO_ROOT)) if path.is_relative_to(REPO_ROOT) else path.name
