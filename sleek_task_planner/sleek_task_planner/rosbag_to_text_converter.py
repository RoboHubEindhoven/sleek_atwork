# Copyright (C) 2025  RoboHub Eindhoven
#
# This program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public License
# version 2 as published by the Free Software Foundation.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

from rosbags.typesys import Stores, get_typestore
from rosbags.highlevel import AnyReader
from pathlib import Path
import sys
import argparse
import subprocess
import time

def main():
    parser = argparse.ArgumentParser(description="Convert a rosbag to ROS2 publish commands.")
    parser.add_argument("bagfile", nargs="?", default=None, help="Name of the rosbag file (in include/rosbags/)")
    parser.add_argument("--auto-publish", action="store_true", help="If set, auto-publish the first message until received.")
    args = parser.parse_args()

    if not args.bagfile:
        print("Usage: python rosbag_to_text_converter.py <bagfile> [--auto-publish]")
        sys.exit(1)

    # Allow user to omit the .bag extension on the command line.
    # We'll try the provided name as-is, and if it doesn't exist, try adding ".bag".
    bagpath = None
    input_arg = args.bagfile
    input_path = Path(input_arg)

    # Helper to form the search filename (when not absolute)
    def _with_bag_suffix(name: str) -> str:
        return name if name.lower().endswith('.bag') else name + '.bag'

    # Case 1: absolute path provided
    if input_path.is_absolute():
        if input_path.exists():
            bagpath = input_path.resolve()
        else:
            alt = input_path.with_suffix('.bag') if input_path.suffix.lower() != '.bag' else input_path
            if alt.exists():
                bagpath = alt.resolve()
            else:
                # fall back to looking in package/share/rosbags etc using only the filename
                search_name = _with_bag_suffix(input_path.name)
    else:
        # Not absolute: try package install share, then package source include, then cwd
        search_name = _with_bag_suffix(input_path.name)

    if bagpath is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            pkg_share = get_package_share_directory('task_planner')
            pkg_candidate = Path(pkg_share) / 'include' / 'rosbags' / search_name
        except Exception:
            pkg_candidate = Path(__file__).parent.parent / 'include' / 'rosbags' / search_name

        src_candidate = (Path(__file__).parent.parent / 'include' / 'rosbags' / search_name)
        cwd_candidate = Path.cwd() / search_name

        if pkg_candidate.exists():
            bagpath = pkg_candidate.resolve()
        elif src_candidate.exists():
            bagpath = src_candidate.resolve()
        elif cwd_candidate.exists():
            bagpath = cwd_candidate.resolve()
        else:
            # last attempt: construct the installed-package path (useful for error message)
            bagpath = pkg_candidate

    if not bagpath.exists():
        print(f"Bag file not found: {bagpath}")
        sys.exit(1)

    # Keep output naming consistent with existing files (e.g. ATT1_25.bag.txt).
    output_basename = Path(search_name).name  # includes .bag
    output_path = (Path(__file__).parent.parent / 'include' / 'text' / f"{output_basename}.txt").resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    typestore = get_typestore(Stores.ROS2_HUMBLE)

    first_msg_cmd = None

    with AnyReader([bagpath], default_typestore=typestore) as reader, open(output_path, 'w') as f_out:
        connections = [x for x in reader.connections if x.topic == '/atwork_commander/task']

        if not connections:
            print("No messages found on topic '/atwork_commander/task'.")
            sys.exit(0)

        print(f"Converting rosbag: {bagpath}")
        print(f"Saving to: {output_path}\n")

        for i, (connection, timestamp, rawdata) in enumerate(reader.messages(connections=connections)):
            if connection.msgtype == 'atwork_commander_msgs/msg/Task':
                msg = reader.deserialize(rawdata, connection.msgtype)
                msg_str = str(msg).replace('"', '\\"')
                output_line = f'ros2 topic pub --once /rosbag_data std_msgs/String "data: {msg_str}"\n'
                
                # Write only the first message
                f_out.write(output_line)
                first_msg_cmd = output_line.strip()
                break  # Exit after the first message

                # --- Uncomment this block to write all messages instead ---
                # f_out.write(output_line)
                # if i == 0:
                #     first_msg_cmd = output_line.strip()

    print(f"\nDone! First message saved in ROS2 publish format to: {output_path}")

    if args.auto_publish and first_msg_cmd:
        print("Auto-publishing the first message until received (Ctrl+C to stop)...")
        try:
            while True:
                proc = subprocess.Popen(first_msg_cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                received = False
                for line in proc.stdout:
                    if "publisher: beginning loop" in line:
                        received = True
                proc.wait()
                if received and proc.returncode == 0:
                    print("Message was received by a subscriber. Stopping auto-publish.")
                    break
                time.sleep(1)
        except KeyboardInterrupt:
            print("\n\nStopped auto-publishing.")

if __name__ == '__main__':
    main()
