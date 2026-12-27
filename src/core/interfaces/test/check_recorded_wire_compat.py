"""Verify real legacy CDR records decode identically with robot_interfaces."""

import argparse
import collections
import json

import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_uri", help="Directory containing metadata.yaml and MCAP")
    args = parser.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag_uri, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    custom = {name: (get_message(type_name),
                     get_message(type_name.replace("sim2real_msgs/", "robot_interfaces/")))
              for name, type_name in types.items()
              if type_name.startswith("sim2real_msgs/msg/")}
    if not custom:
        raise ValueError("bag has no legacy custom message topics")
    counts = collections.Counter()
    padding_variants = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in custom:
            continue
        legacy_type, new_type = custom[topic]
        legacy = deserialize_message(data, legacy_type)
        migrated = deserialize_message(data, new_type)
        if message_to_ordereddict(legacy) != message_to_ordereddict(migrated):
            raise AssertionError(f"{topic} message {counts[topic]}: decoded fields differ")
        encoded = serialize_message(migrated)
        if serialize_message(legacy) != encoded:
            raise AssertionError(f"{topic} message {counts[topic]}: old/new CDR differs")
        if encoded != data:
            # Some writers retain up to three zero bytes of final CDR alignment.
            common = min(len(data), len(encoded))
            trailing = data[common:] if len(data) > common else encoded[common:]
            if (data[:common] != encoded[:common] or len(trailing) > 3 or
                    any(byte != 0 for byte in trailing)):
                raise AssertionError(f"{topic} message {counts[topic]}: CDR content differs")
            padding_variants += 1
        counts[topic] += 1
    missing = sorted(set(custom) - set(counts))
    print(json.dumps({"custom_topics": len(custom), "topics_with_data": len(counts),
                      "messages_checked": sum(counts.values()),
                      "counts": dict(sorted(counts.items())), "empty_topics": missing,
                      "trailing_zero_padding_variants": padding_variants},
                     ensure_ascii=False, sort_keys=True))


if __name__ == "__main__":
    main()
