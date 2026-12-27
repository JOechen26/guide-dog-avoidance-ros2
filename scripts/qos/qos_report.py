#!/usr/bin/env python3
"""Count recorded probe messages and compute loss against the sent count."""

import argparse
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from std_msgs.msg import UInt64MultiArray


def read_bag(bag_dir):
    storage = StorageOptions(uri=str(bag_dir), storage_id='sqlite3')
    converter = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')
    reader = SequentialReader()
    reader.open(storage, converter)
    received = 0
    highest_sent = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != '/qos_probe':
            continue
        message = deserialize_message(data, UInt64MultiArray)
        received += 1
        if len(message.data) >= 2:
            highest_sent = max(highest_sent, int(message.data[1]))
    return received, highest_sent


def loss_rate(sent, received):
    return 100.0 * max(0, sent - received) / sent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reliable_bag', type=Path)
    parser.add_argument('best_effort_bag', type=Path)
    args = parser.parse_args()

    reliable_count, sent_r = read_bag(args.reliable_bag)
    best_effort_count, sent_b = read_bag(args.best_effort_bag)
    sent = max(sent_r, sent_b)
    if sent == 0:
        print('No /qos_probe messages were recorded; check the two record logs.')
        return 1

    reli_loss = loss_rate(sent, reliable_count)
    best_loss = loss_rate(sent, best_effort_count)
    print('QoS recording comparison (same reliable /qos_probe source)')
    print(f'  highest sent sequence count: {sent}')
    print(f'  reliable   : received={reliable_count}, loss={reli_loss:.3f}%')
    print(f'  best_effort: received={best_effort_count}, loss={best_loss:.3f}%')
    print('Values are measured on this VM; 0.000% for both is a valid result.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
