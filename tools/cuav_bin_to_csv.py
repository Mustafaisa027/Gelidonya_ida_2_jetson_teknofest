#!/usr/bin/env python3
"""Convert an already-downloaded local ArduPilot DataFlash BIN to CSV.

This tool never imports ROS, opens serial devices or contacts an FCU.
"""

import argparse
import csv
import math
from pathlib import Path
import sys


def safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    return value


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bin_file', type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--types', help='comma-separated DataFlash message types')
    parser.add_argument('--single-file', action='store_true')
    args = parser.parse_args()
    if not args.bin_file.is_file():
        parser.error(f'input does not exist: {args.bin_file}')
    try:
        from pymavlink import mavutil
    except ImportError:
        parser.error('pymavlink is not installed; install it for this offline tool')
    selected = ({item.strip().upper() for item in args.types.split(',') if item.strip()}
                if args.types else None)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    connection = mavutil.mavlink_connection(
        str(args.bin_file), dialect='ardupilotmega', robust_parsing=True)
    writers = {}
    files = {}
    single_handle = None
    single_writer = None
    try:
        if args.single_file:
            single_handle = (args.output_dir / 'all_messages.csv').open(
                'x', newline='', encoding='utf-8')
            single_writer = csv.writer(single_handle)
            single_writer.writerow(['message_type', 'field', 'value', 'TimeUS'])
        while True:
            message = connection.recv_match(blocking=False)
            if message is None:
                break
            msg_type = message.get_type().upper()
            if msg_type == 'BAD_DATA' or (selected and msg_type not in selected):
                continue
            values = message.to_dict()
            values.pop('mavpackettype', None)
            if args.single_file:
                timestamp = values.get('TimeUS', values.get('TimeMS', ''))
                for field, value in values.items():
                    single_writer.writerow([msg_type, field, safe(value), timestamp])
                continue
            if msg_type not in writers:
                handle = (args.output_dir / f'{msg_type}.csv').open(
                    'x', newline='', encoding='utf-8')
                files[msg_type] = handle
                writers[msg_type] = csv.DictWriter(handle, fieldnames=list(values))
                writers[msg_type].writeheader()
            writer = writers[msg_type]
            writer.writerow({key: safe(values.get(key, '')) for key in writer.fieldnames})
    except Exception as exc:
        print(f'conversion failed: {exc}', file=sys.stderr)
        raise SystemExit(2)
    finally:
        for handle in files.values():
            handle.close()
        if single_handle:
            single_handle.close()


if __name__ == '__main__':
    main()
