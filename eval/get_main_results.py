# Get the results of the newest simulation tests on main from GitHub, for report_scenarios.py

# Writes <folder>/01, 02... from old to new. What GitHub has deleted since is left out
# Needs the gh command, and the environment variables GH_TOKEN and GH_REPO (owner/name)

# Start from root:
#   python3 eval/get_main_results.py history --count 10

import argparse
import io
import json
import os
import pathlib
import subprocess
import zipfile

WORKFLOW = 'simulation.yml'
ARTIFACT = 'simulation-results'


# path below the repo in GitHub's API -> what it answers
# Raises CalledProcessError if it refuses
def ask_github(path: str) -> bytes:
    return subprocess.run(['gh', 'api', f"repos/{os.environ['GH_REPO']}/{path}"],
                          stdout=subprocess.PIPE, check=True).stdout


# number of runs -> ids of the newest runs that a push to main started, from old to new
# Without the run that asks. Pushes to a fork or a pull request start no such run
def runs_of_main(count: int) -> list:
    listed = json.loads(ask_github(
        f'actions/workflows/{WORKFLOW}/runs?branch=main&event=push&per_page={count + 1}'))
    ids = [run['id'] for run in listed['workflow_runs']
           if str(run['id']) != os.environ.get('GITHUB_RUN_ID')]
    return ids[:count][::-1]


# id of a run -> its results as a zip, None if it has none or GitHub has deleted them
def results_of(run: int) -> bytes | None:
    listed = json.loads(ask_github(f'actions/runs/{run}/artifacts?name={ARTIFACT}'))
    ids = [artifact['id'] for artifact in listed['artifacts'] if not artifact['expired']]
    # A run that was started again has the ones of its last try as well, with a higher id
    return ask_github(f'actions/artifacts/{max(ids)}/zip') if ids else None


def main():
    parser = argparse.ArgumentParser(description='Get earlier results of the simulation tests')
    parser.add_argument('folder', type=pathlib.Path)
    parser.add_argument('--count', type=int, default=10, help='runs to look at, at most 99')
    args = parser.parse_args()
    if not 1 <= args.count <= 99:
        parser.error('--count must be from 1 to 99')
    archives = [results_of(run) for run in runs_of_main(args.count)]
    archives = [archive for archive in archives if archive is not None]
    for number, archive in enumerate(archives, start=1):
        with zipfile.ZipFile(io.BytesIO(archive)) as f:
            f.extractall(args.folder / f'{number:02}')
    print(f'got {len(archives)} earlier results')


if __name__ == '__main__':
    main()
