# Blur the captured frames step by step, score their sharpness and check the marker still reads

# Start from root after eval/capture_frames.py:
#   python3 eval/focus_vs_blur.py
# Writes results/focus_vs_blur.json (one row per blur level) and .csv (one row per frame and level)

import argparse
import math
import pathlib
import re
from statistics import mean
import sys

from common import load_camera, load_markers, metadata, rel, REPO_ROOT, RUNS_DIR, write_result
import cv2

# Score with the focus node's own code so the threshold matches what runs on the robot
sys.path.insert(0, str(REPO_ROOT / 'ros2_ws' / 'src' / 'inspector_focus'))
from inspector_focus import tenengrad as tg  # noqa: E402

SIGMAS_PX = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0]
FRAME_NAME = re.compile(r'^.+_(?:aisle|wall)_(?P<marker_id>\d+)_\d+\.png$')


# Finds markers with the same settings as aruco_detector_node
class MarkerReader:

    # dictionary name such as DICT_4X4_50 and the inspection_camera.yaml settings
    def __init__(self, dictionary_name: str, camera: dict):
        self._dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))
        self._params = cv2.aruco.DetectorParameters_create()
        self._params.adaptiveThreshWinSizeMin = camera['threshold_window_min_px']
        self._params.adaptiveThreshWinSizeStep = camera['threshold_window_step_px']
        self._min_side_px = camera['min_marker_side_px']

    # gray 8-bit image and marker id -> True if that marker is found and big enough
    def reads(self, gray, marker_id: int) -> bool:
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self._dictionary, parameters=self._params)
        if ids is None:
            return False
        for marker, found_id in zip(corners, ids.flatten()):
            points = marker.reshape(4, 2)
            shortest = min(cv2.norm(points[i] - points[(i + 1) % 4]) for i in range(4))
            if found_id == marker_id and shortest >= self._min_side_px:
                return True
        return False


# frame paths -> one row per frame and blur level with its score and whether the marker was read
# Raises SystemExit if a frame cannot be read or its name has no marker id
def score_frames(paths: list, reader: MarkerReader) -> list:
    rows = []
    for path in paths:
        match = FRAME_NAME.match(path.name)
        image = cv2.imread(str(path))
        if match is None or image is None:
            raise SystemExit(f'cannot use frame {path.name}')
        marker_id = int(match['marker_id'])
        for sigma in SIGMAS_PX:
            blurred = cv2.GaussianBlur(image, (0, 0), sigma) if sigma > 0 else image
            gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
            rows.append({
                'frame': path.name,
                'marker_id': marker_id,
                'sigma_px': sigma,
                'tenengrad': round(tg.tenengrad(tg.to_gray(blurred)), 1),
                'marker_read': int(reader.reads(gray, marker_id)),
            })
    return rows


# rows and threshold in use -> summary per blur level, lowest blur first
def summarise(rows: list, threshold: float) -> list:
    levels = []
    for sigma in sorted({r['sigma_px'] for r in rows}):
        at = [r for r in rows if r['sigma_px'] == sigma]
        scores = [r['tenengrad'] for r in at]
        levels.append({
            'sigma_px': sigma,
            'frames': len(at),
            'mean_tenengrad': round(mean(scores), 1),
            'min_tenengrad': min(scores),
            'max_tenengrad': max(scores),
            'read_pct': round(100 * sum(r['marker_read'] for r in at) / len(at), 1),
            'blurry_pct': round(100 * sum(s < threshold for s in scores) / len(at), 1),
        })
    return levels


# summary per blur level -> log scale midpoint of lowest unblurred and highest failing level score
# None if every marker was read at every level, or if the two scores overlap
def suggest_threshold(levels: list) -> float | None:
    sharp_min = levels[0]['min_tenengrad']
    failing_max = next((lv['max_tenengrad'] for lv in levels if lv['read_pct'] < 100.0), None)
    if failing_max is None or failing_max >= sharp_min:
        return None
    # 2 significant figures, as the scores vary too much between frames for more to mean anything
    return float(f'{math.sqrt(sharp_min * failing_max):.2g}')


def main():
    parser = argparse.ArgumentParser(description='Focus score and marker reading against blur')
    parser.add_argument('--frames', type=pathlib.Path, default=RUNS_DIR / 'frames')
    args = parser.parse_args()
    paths = sorted(args.frames.glob('*.png'))
    if not paths:
        raise SystemExit(f'No frames in {rel(args.frames)}. Run eval/capture_frames.py first.')

    camera = load_camera()
    rows = score_frames(paths, MarkerReader(load_markers()['dictionary'], camera))
    levels = summarise(rows, camera['focus_threshold'])
    metrics = {
        'threshold': camera['focus_threshold'],
        'suggested_threshold': suggest_threshold(levels),
        'levels': levels,
    }
    out = write_result('focus_vs_blur', metadata(__file__, [args.frames]), metrics, rows)
    print(f'wrote {rel(out)}')
    suggested = metrics['suggested_threshold']
    if suggested is None:
        suggested = 'none (no level loses markers, or it scores as high as unblurred frames)'
    print(f"threshold in use {metrics['threshold']}, suggested by these frames {suggested}")


if __name__ == '__main__':
    main()
