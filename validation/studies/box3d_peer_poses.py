"""Preserve a frame-by-frame receipt before releasing a temporary 1200-frame pose stream."""
import argparse
import csv
import hashlib
import json
from pathlib import Path


def receipt(poses, log, output, frames):
    trace = [json.loads(s) for s in log.read_text(encoding='utf-8-sig').splitlines() if s.startswith('{"frame":')]
    if [r['frame'] for r in trace] != list(range(frames)):
        raise ValueError(f'incomplete trace {log}')
    whole = hashlib.sha256()
    fields = None
    count = 0
    with poses.open('rb') as source, output.open('w', newline='', encoding='ascii') as ledger:
        writer = csv.writer(ledger, lineterminator='\n')
        writer.writerow(('frame', 'sha256'))
        for count, row in enumerate(source, 1):
            whole.update(row)
            n = len(row.split())
            if fields is None:
                fields = n
            if not n or n != fields or n % 7:
                raise ValueError(f'incomplete pose at frame {count-1}')
            writer.writerow((count-1, hashlib.sha256(row).hexdigest()))
    if count != frames:
        raise ValueError(f'incomplete poses {poses}')
    print(whole.hexdigest().upper())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ('poses', 'log', 'output'):
        parser.add_argument(argument, type=Path)
    parser.add_argument('frames', type=int)
    args = parser.parse_args()
    receipt(args.poses, args.log, args.output, args.frames)
