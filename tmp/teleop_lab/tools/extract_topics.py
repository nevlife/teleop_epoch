#!/usr/bin/env python3
"""Copies a few topics out of the mcap files inside a stored (uncompressed) zip into a small bag,
without unpacking the zip. The mcap index is used, so only chunks holding those topics are read.
Usage: extract_topics.py ZIP OUT_DIR TOPIC..."""

import sys
import zipfile

import rosbag2_py
from mcap.reader import make_reader


def main():
    zpath, out, topics = sys.argv[1], sys.argv[2], sys.argv[3:]
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=out, storage_id='mcap'),
        rosbag2_py.ConverterOptions('cdr', 'cdr'),
    )
    created = set()
    with zipfile.ZipFile(zpath) as z:
        members = sorted(n for n in z.namelist() if n.endswith('.mcap'))
        for name in members:
            count = 0
            with z.open(name) as f:
                reader = make_reader(f)
                for schema, channel, message in reader.iter_messages(topics=topics):
                    if channel.topic not in created:
                        writer.create_topic(
                            rosbag2_py.TopicMetadata(
                                id=0,
                                name=channel.topic,
                                type=schema.name,
                                serialization_format='cdr',
                            )
                        )
                        created.add(channel.topic)
                    writer.write(channel.topic, message.data, message.log_time)
                    count += 1
            print(f'{name}: {count} messages', flush=True)


main()
