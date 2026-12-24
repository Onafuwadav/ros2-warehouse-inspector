# Runs recorded by eval/run_faults.sh -> how many staged faults are found: results/incidents.json

# Usage from backend/:
#   python measure_incidents.py [folder of the recordings]

import argparse
import json
import pathlib
import sys
import time
from collections import Counter
from dataclasses import dataclass

from app.config import BACKEND_DIR
from app.incidents import find_incidents
from app.models import IncidentKind
from app.recordings import find_file, read_recording

sys.path.insert(0, str(BACKEND_DIR.parent / 'eval'))
from common import RUNS_DIR, metadata, write_result  # noqa: E402

# Faults of eval/run_with_fault.py -> the incident that each has to be found as
FAULTS = {
    'push': IncidentKind.POSITION_JUMP,
    'wall_in': IncidentKind.STUCK,
    'crowd': IncidentKind.TOO_CLOSE,
    'load': IncidentKind.OVERLOADED,
}
# An incident that begins later than this after the fault does not count as finding it
FOUND_WITHIN_S = 60.0
# Both are times of the same computer, one written before the fault and one when it is felt
EARLY_S = 1.0


@dataclass
class Tried:
    name: str
    # From the start of the run to the end of the recording
    length_s: float
    # Time that reading the recording and searching it took
    took_s: float
    # Kind and start of each incident, from the start of the run (s)
    incidents: list[tuple[IncidentKind, float]]
    fault: str | None = None
    staged_s: float | None = None

    # Time from the fault to the incident that shows it, None if there is none
    @property
    def found_after_s(self) -> float | None:
        if self.fault is None or self.staged_s is None:
            return None
        for kind, start_s in self.incidents:
            after_s = start_s - self.staged_s
            if kind is FAULTS[self.fault] and -EARLY_S <= after_s <= FOUND_WITHIN_S:
                return max(after_s, 0.0)
        return None

    # Incidents that no fault can have caused
    @property
    def unprovoked(self) -> list[IncidentKind]:
        return [
            kind
            for kind, start_s in self.incidents
            if self.staged_s is None or start_s < self.staged_s - EARLY_S
        ]

    # Incidents since the fault
    @property
    def provoked(self) -> list[IncidentKind]:
        if self.staged_s is None:
            return []
        return [kind for kind, start_s in self.incidents if start_s >= self.staged_s - EARLY_S]

    # How long nothing was done to the robot
    @property
    def normal_s(self) -> float:
        if self.staged_s is None:
            return self.length_s
        return min(max(self.staged_s, 0.0), self.length_s)


# folder of one run of run_faults.sh -> its recordings, more than one for deliveries
def try_run(folder: pathlib.Path) -> list[Tried]:
    staged = None
    if (folder / 'staged.json').exists():
        staged = json.loads((folder / 'staged.json').read_text())
    tried = []
    for path in sorted(path for path in folder.iterdir() if path.is_dir()):
        began = time.perf_counter()
        recording = read_recording(find_file(path))
        found = find_incidents(recording)
        one = Tried(
            f'{folder.name}/{path.name}',
            recording.length_s - recording.began_s,
            time.perf_counter() - began,
            [(incident.kind, incident.start_s - recording.began_s) for incident in found],
        )
        if staged:
            one.fault = staged['fault']
            one.staged_s = staged['unix_s'] - recording.start_ns / 1e9 - recording.began_s
        tried.append(one)
    if not tried:
        raise SystemExit(f'{folder.name} has no recording')
    if staged is None and folder.name.rpartition('_')[0] in FAULTS:
        raise SystemExit(f'the fault of {folder.name} was not staged, record it again')
    if staged and len(tried) != 1:
        raise SystemExit(f'{folder.name} has {len(tried)} recordings of one fault')
    return tried


def summarise(tried: list[Tried]) -> dict:
    faults = []
    for fault, kind in FAULTS.items():
        runs = [one for one in tried if one.fault == fault]
        after = [one.found_after_s for one in runs if one.found_after_s is not None]
        faults.append(
            {
                'fault': fault,
                'kind': kind.value,
                'staged': len(runs),
                'found': len(after),
                # Incidents of other kinds after the fault, which it may have caused as well
                'others': dict(
                    Counter(k.value for one in runs for k in one.provoked if k is not kind)
                ),
                'mean_after_s': round(sum(after) / len(after), 1) if after else None,
            }
        )
    length_s = sum(one.length_s for one in tried)
    return {
        'faults': faults,
        'normal': {
            'minutes': round(sum(one.normal_s for one in tried) / 60, 1),
            'incidents': dict(Counter(kind.value for one in tried for kind in one.unprovoked)),
        },
        'recorded_minutes': round(length_s / 60, 1),
        's_per_10_minutes': round(sum(one.took_s for one in tried) / length_s * 600, 2),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Count the staged faults that are found')
    parser.add_argument('folder', type=pathlib.Path, nargs='?', default=RUNS_DIR / 'faults')
    args = parser.parse_args()
    folders = sorted(args.folder.glob('*_*'))
    if not folders:
        raise SystemExit('no recordings there, run eval/run_faults.sh first')
    tried = [one for folder in folders for one in try_run(folder)]
    for one in tried:
        listed = ', '.join(f'{kind.value} at {start_s:.0f} s' for kind, start_s in one.incidents)
        at = '' if one.staged_s is None else f', {one.fault} at {one.staged_s:.0f} s'
        print(f'{one.name}: {one.length_s:.0f} s{at}: {listed or "nothing"}')
    write_result('incidents', metadata(__file__, folders), summarise(tried))


if __name__ == '__main__':
    main()
