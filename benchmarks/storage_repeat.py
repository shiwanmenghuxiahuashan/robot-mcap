#!/usr/bin/env python3
"""Alternate storage writers, retain verified CSVs, and summarize repeatability."""
import argparse
import csv
import json
import os
import hashlib
import platform
from pathlib import Path
import statistics
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument('binary', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--mib', type=int, default=4096)
parser.add_argument('--rounds', type=int, default=5)
parser.add_argument('--ablation', action='store_true')
args = parser.parse_args()
if args.mib <= 0 or args.rounds < 1:
    parser.error('mib and rounds must be positive')
args.output.mkdir(parents=True, exist_ok=False)
binary = args.binary.resolve()
metadata = {
    'binary': str(binary),
    'binary_sha256': hashlib.sha256(binary.read_bytes()).hexdigest(),
    'kernel': platform.release(),
    'cpu_count': os.cpu_count(),
    'load_average': os.getloadavg(),
    'mib': args.mib, 'rounds': args.rounds, 'crc_ablation': args.ablation,
}
(args.output / 'environment.json').write_text(json.dumps(metadata, indent=2) + '\n')
records = []
for payload in (1024, 65536):
    for mode in ('close', 'fsync'):
        for run in range(1, args.rounds + 1):
            sides = ['ours', 'rosbag2'] if run % 2 else ['rosbag2', 'ours']
            if args.ablation:
                sides = ['rosbag2']
            for side in sides:
                name = f'{payload}-{mode}-{run}-{side}'
                env = os.environ.copy()
                env.pop('ROBOT_MCAP_BENCH_NO_CRC', None)
                if args.ablation:
                    env['ROBOT_MCAP_BENCH_NO_CRC'] = '1'
                command = [str(binary), side, str(args.output / name),
                           str(payload), str(args.mib), mode]
                with (args.output / f'{name}.csv').open('w') as out, \
                     (args.output / f'{name}.err').open('w') as err:
                    subprocess.run(command, stdout=out, stderr=err, env=env, check=True)
                rows = list(csv.DictReader((args.output / f'{name}.csv').open()))
                if len(rows) != 1 or rows[0]['verified'] != 'true':
                    raise RuntimeError(f'unverified result: {name}')
                records.append(rows[0] | {'run': run})
                print(f'completed {name}', flush=True)
(args.output / 'summary.json').write_text(json.dumps(records, indent=2) + '\n')
for payload in ('1024', '65536'):
    for mode in ('close', 'fsync'):
        for side in ('ours', 'rosbag2'):
            group = [r for r in records if r['payload_bytes'] == payload and
                     r['durability'] == mode and r['side'] == side]
            if not group:
                continue
            values = [float(r['mib_per_s']) for r in group]
            print(payload, mode, side, statistics.median(values), min(values), max(values))
