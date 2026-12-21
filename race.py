"""Run a local Silverstone race or verify the archived decisions and rulings."""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime

ROOT = Path(__file__).resolve().parent
HOST = ROOT / 'AiGrandPrix/bin/Release/net8.0/AiGrandPrix.dll'


def read(file):
    return json.loads(file.read_text(encoding='utf-8-sig'))


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['demo', 'race', 'replay'])
    parser.add_argument('session', choices=['sprint', 'feature'], nargs='?', default='feature')
    parser.add_argument('--drivers', nargs='+', help='team numbers in starting order or paths to trusted local Python files')
    parser.add_argument('--laps', type=int, choices=range(1, 26))
    parser.add_argument('--seconds', type=int, help='short practice benchmark, 1 to 600 simulated seconds')
    parser.add_argument('--records', type=Path, default=ROOT / 'records')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.mode != 'race' and (args.drivers or args.laps or args.seconds):
        parser.error('Only race accepts --drivers, --laps and --seconds')
    data = ROOT / 'silverstone' / args.session
    out = (args.output or ROOT / 'runs' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')).resolve()
    if out.exists():
        parser.error('Choose a new output directory')
    dotnet = os.environ.get('AGP_DOTNET', 'dotnet')
    subprocess.run([dotnet, 'build', 'AiGrandPrix', '-c', 'Release', '-m:1', '-v:q', '-p:NuGetAudit=false'], cwd=ROOT, check=True)

    def engine(*flags):
        subprocess.run([dotnet, HOST, *flags], cwd=ROOT, check=True)

    if args.mode == 'demo':
        engine('--laps', '2', '--seed', '42', '--output', out)
    elif args.mode == 'race':
        teams = args.drivers or [r['team'] for r in read(data / 'grid.json')]
        if not 1 <= len(teams) <= 12:
            parser.error('Provide 1 to 12 drivers')
        flags = []
        for team in teams:
            file = (ROOT / 'drivers' / args.session / ('team-' + team.zfill(2)) / 'driver.py'
                    if team.isdecimal() else Path(team).resolve())
            if not file.is_file():
                parser.error(f'No driver at {file}')
            flags.extend(['--driver', file])
        if args.seconds is not None:
            flags.extend(['--benchmark-seconds', str(args.seconds)])
        laps = args.laps or (5 if args.session == 'sprint' else 25)
        engine('--python', sys.executable, '--laps', str(laps), '--seed', '42', '--output', out, *flags)
    else:
        trace = args.records.resolve() / args.session / 'commands.jsonl'
        if not trace.is_file():
            parser.error(f'Unpack the corresponding Release archive into {args.records}. Expected {trace}')
        engine('--replay', trace, '--no-telemetry', '--output', out / 'raw')
        engine('--review', out / 'raw/summary.json', '--verdicts', data / 'collisions.json',
               '--track-verdicts', data / 'track-limits.json', '--output', out / 'reviewed')
        for stage in ['raw', 'reviewed']:
            actual = read(out / stage / 'summary.json')
            expected = read(data / (stage + '.json'))
            if actual != expected:
                diff = sorted(k for k in actual.keys() | expected.keys() if actual.get(k) != expected.get(k))
                raise SystemExit(f'{stage} differs from the archive in {diff}')
        print('Both summaries match the archived race.')
    print('Results:', out)


if __name__ == '__main__':
    run()
