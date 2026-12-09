#!/usr/bin/env python3
"""Offline ArduPilot Rover DataFlash BIN to TEKNOFEST telemetry CSV.

This utility is never launched by ROS.  It requires pymavlink on the offline
analysis computer and fails closed when mandatory messages/fields or their
observed >=1 Hz rate are absent.
"""

import argparse
import csv
import math
from pathlib import Path


HEADER = [
    'timestamp', 'lat', 'lon', 'ground_speed_mps', 'roll_deg', 'pitch_deg',
    'heading_deg', 'speed_setpoint_mps', 'heading_setpoint_deg',
]
MANDATORY = {
    'GPS': ('TimeUS', 'Lat', 'Lng', 'Spd'),
    'ATT': ('TimeUS', 'Roll', 'Pitch', 'Yaw'),
    'PIDA': ('TimeUS', 'Tar'),
    'NTUN': ('TimeUS', 'DesYaw'),
}


def message_record(message):
    kind = message.get_type()
    if kind not in MANDATORY:
        return None
    missing = [name for name in MANDATORY[kind]
               if not hasattr(message, name)]
    if missing:
        raise ValueError(f'{kind} missing fields: {", ".join(missing)}')
    return kind, {name: float(getattr(message, name))
                  for name in MANDATORY[kind]}


def observed_rate_hz(records):
    if len(records) < 2:
        return 0.0
    duration = (records[-1]['TimeUS'] - records[0]['TimeUS']) / 1e6
    return 0.0 if duration <= 0.0 else (len(records) - 1) / duration


def latest_at(records, time_us, start_index=0):
    index = start_index
    while index + 1 < len(records) and records[index + 1]['TimeUS'] <= time_us:
        index += 1
    return records[index], index


def rows_from_records(records, minimum_rate_hz=1.0):
    for kind in MANDATORY:
        if kind not in records or not records[kind]:
            raise ValueError(f'mandatory DataFlash message absent: {kind}')
        rate = observed_rate_hz(records[kind])
        if rate + 1e-9 < minimum_rate_hz:
            raise ValueError(
                f'{kind} observed rate {rate:.3f} Hz is below '
                f'{minimum_rate_hz:.1f} Hz')

    indices = {'ATT': 0, 'PIDA': 0, 'NTUN': 0}
    last_output_us = None
    for gps in records['GPS']:
        time_us = gps['TimeUS']
        if last_output_us is not None and time_us - last_output_us < 1e6:
            continue
        selected = {}
        for kind in indices:
            selected[kind], indices[kind] = latest_at(
                records[kind], time_us, indices[kind])
        att, speed, nav = selected['ATT'], selected['PIDA'], selected['NTUN']
        values = (
            time_us / 1e6, gps['Lat'], gps['Lng'], gps['Spd'],
            att['Roll'], att['Pitch'], att['Yaw'], speed['Tar'], nav['DesYaw'])
        if not all(math.isfinite(value) for value in values):
            raise ValueError('non-finite mandatory telemetry value')
        last_output_us = time_us
        yield values


def read_bin(path):
    try:
        from pymavlink import mavutil
    except ImportError as exc:
        raise RuntimeError(
            'pymavlink is required offline: '
            'python3 -m pip install pymavlink') from exc
    connection = mavutil.mavlink_connection(str(path))
    records = {kind: [] for kind in MANDATORY}
    while True:
        message = connection.recv_match(type=list(MANDATORY), blocking=False)
        if message is None:
            break
        record = message_record(message)
        if record is not None:
            records[record[0]].append(record[1])
    return records


def export(input_path, output_path):
    records = read_bin(input_path)
    rows = list(rows_from_records(records))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        writer.writerows(rows)
    return records, len(rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input_bin', type=Path)
    parser.add_argument('output_csv', type=Path, nargs='?',
                        default=Path('telemetry.csv'))
    args = parser.parse_args()
    records, row_count = export(args.input_bin, args.output_csv)
    rates = ', '.join(
        f'{kind}={observed_rate_hz(values):.2f}Hz'
        for kind, values in records.items())
    print(f'wrote {row_count} rows to {args.output_csv}; {rates}')


if __name__ == '__main__':
    main()
