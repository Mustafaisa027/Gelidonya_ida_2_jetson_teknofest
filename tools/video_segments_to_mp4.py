#!/usr/bin/env python3
"""Offline ordered MPEG-TS to MP4 stream-copy remux tool."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile


def ordered_segments(directory):
    return sorted(Path(directory).glob('*.ts'))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('segment_dir', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    segments = ordered_segments(args.segment_dir)
    if not segments:
        parser.error('no .ts segments found')
    if args.output.exists():
        parser.error(f'output already exists: {args.output}')
    indices = []
    for path in segments:
        try:
            indices.append(int(path.stem.rsplit('_', 1)[1]))
        except (IndexError, ValueError):
            print(f'warning: nonstandard segment name: {path.name}', file=sys.stderr)
    if indices and indices != list(range(indices[0], indices[0] + len(indices))):
        print('warning: segment numbering has gaps', file=sys.stderr)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', suffix='.ffconcat') as manifest:
        manifest.write('ffconcat version 1.0\n')
        for segment in segments:
            escaped = str(segment.resolve()).replace("'", "'\\''")
            manifest.write(f"file '{escaped}'\n")
        manifest.flush()
        command = ['ffmpeg', '-hide_banner', '-loglevel', 'warning',
                   '-f', 'concat', '-safe', '0', '-i', manifest.name,
                   '-c', 'copy', '-movflags', '+faststart', str(args.output)]
        result = subprocess.run(command, check=False)
    if result.returncode:
        args.output.unlink(missing_ok=True)
        raise SystemExit(result.returncode)
    print(args.output)


if __name__ == '__main__':
    main()
