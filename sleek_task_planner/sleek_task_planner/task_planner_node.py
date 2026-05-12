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

#!/usr/bin/env python3

import sys
import rclpy
from std_msgs.msg import String

from .rosbag_parser_class import RosbagParser
from .subscriber_class import ROS2Subscriber
from .action_client import ExecuteTreeClient

from rclpy.executors import SingleThreadedExecutor
import json
import argparse
import yaml
from pathlib import Path
import re
from ament_index_python.packages import get_package_share_directory


def send_and_wait(tree_client, executor, target_tree, payload, print_tree_name=True):
    if print_tree_name:
        print(f"\n--- Executing tree: {target_tree} ---")

    goal_handle_future = tree_client.send_goal(target_tree=target_tree, payload=payload)
    while not goal_handle_future.done():
        executor.spin_once(timeout_sec=0.1)

    goal_handle = goal_handle_future.result()
    if not goal_handle.accepted:
        print("Goal was rejected by the action server.")
        return None, {}

    result_future = goal_handle.get_result_async()
    while not result_future.done():
        executor.spin_once(timeout_sec=0.1)

    result = result_future.result().result
    print(f"{target_tree} result: {result.return_message}")

    lines  = result.return_message.splitlines()
    stored = {}
    for line in lines:
        if line.strip().startswith("current_stored_objects:"):
            try:
                stored = json.loads(line.strip().split(":", 1)[1].strip())
            except json.JSONDecodeError:
                print("Warning: Could not parse current_stored_objects from result.")
    return result, stored


def get_table_type(table_name):
    # Only WS workstations are supported
    if table_name.startswith('WS'):
        return "work_station"
    return "unknown"


def build_payload(table_name, pick_objs, place_objs, drop_locations, current_stored_objects):
    formatted_place_objects = [
        {"id": obj_id, "drop_location": drop_locations.get(obj_id, table_name)}
        for obj_id in place_objs
    ]
    return {
        "table":                  table_name,
        "pick_objects":           pick_objs,
        "place_objects":          formatted_place_objects,
        "current_stored_objects": current_stored_objects
    }


def load_debug_yaml(yaml_filename=None):
    if yaml_filename is None:
        yaml_filename = "debug.yaml"

    try:
        package_share_directory = get_package_share_directory('sleek_task_planner')
        yaml_path = Path(package_share_directory) / "debug_yaml" / yaml_filename

        if not yaml_path.exists():
            print(f"Error: YAML file not found: {yaml_path}")
            yaml_dir = yaml_path.parent
            if yaml_dir.exists():
                available = [f.name for f in yaml_dir.glob("*.yaml")]
                if available:
                    print("Available YAML files:")
                    for name in available:
                        print(f"  - {name}")
                else:
                    print("  No YAML files found in debug directory.")
            else:
                print(f"  Debug YAML directory not found: {yaml_dir}")
            return None

        with open(yaml_path, 'r') as f:
            config = yaml.safe_load(f)
            print(f"Loaded debug configuration from: {yaml_path.name}")
            return config

    except Exception as e:
        print(f"Error loading YAML file: {e}")

        try:
            fallback_path = Path(__file__).parent.parent / "include" / "debug_yaml" / yaml_filename
            if fallback_path.exists():
                with open(fallback_path, 'r') as f:
                    config = yaml.safe_load(f)
                    print(f"Loaded debug configuration from fallback path: {fallback_path.name}")
                    return config
        except Exception:
            pass

        return None


def create_name_to_id_mapping():
    temp_parser = RosbagParser("")
    return {name: obj_id for obj_id, name in temp_parser.object_type_dict.items()}


def convert_objects_to_ids(objects_list, name_to_id_map, context=""):
    converted = []
    for obj in objects_list:
        if isinstance(obj, int):
            converted.append(obj)
        elif isinstance(obj, str):
            if obj in name_to_id_map:
                converted.append(name_to_id_map[obj])
            else:
                print(f"Warning: Unknown object name '{obj}' in {context}.")
        else:
            print(f"Warning: Invalid object format '{obj}' in {context}.")
    return converted


def convert_place_objects_to_ids(place_objects, name_to_id_map, context=""):
    converted = []
    for place_obj in place_objects:
        if 'name' in place_obj:
            obj_name = place_obj['name']
            if obj_name in name_to_id_map:
                converted.append({
                    'id':            name_to_id_map[obj_name],
                    'drop_location': place_obj.get('drop_location', '')
                })
            else:
                print(f"Warning: Unknown object name '{obj_name}' in {context}.")
        elif 'id' in place_obj:
            converted.append(place_obj)
        else:
            print(f"Warning: Place object missing 'name' or 'id' in {context}.")
    return converted


def execute_rosbag_tables(tree_client, executor, pick_dict, place_dict, rosbag_parser):
    """
    Execute behavior tree operations for each table derived from rosbag data.
    Iterates through all WS tables that have pick or place operations and sends
    them to the behavior tree action server sequentially.
    """
    all_tables = sorted(set(pick_dict.keys()) | set(place_dict.keys()))
    current_stored_objects = {"storage_1": [], "storage_2": [], "storage_3": []}

    if not all_tables:
        print("No tables with operations found. Nothing to execute.")
        return

    print(f"Executing {len(all_tables)} table(s)...\n")

    for i, table_name in enumerate(all_tables, 1):
        pick_objs  = pick_dict.get(table_name, [])
        place_objs = place_dict.get(table_name, [])

        payload = {
            "table":                  table_name,
            "pick_objects":           pick_objs,
            "place_objects":          place_objs,
            "current_stored_objects": current_stored_objects
        }

        result, updated_stored = send_and_wait(
            tree_client, executor, "OnlyManipulation", json.dumps(payload)
        )

        if result is None:
            print(f"Warning: Table {table_name} execution returned no result. Continuing with next table.")
        elif updated_stored:
            current_stored_objects = updated_stored
            print(f"Updated stored objects: {current_stored_objects}")

        print(f"Step {i}/{len(all_tables)} completed.\n")


def main(args=None):
    sys.stdout.reconfigure(line_buffering=True)
    rclpy.init(args=args)

    from rclpy.utilities import remove_ros_args
    args_without_ros = remove_ros_args(args or sys.argv)

    parser = argparse.ArgumentParser(description="Sleek task planner node.")
    parser.add_argument("--debug", nargs='?', const="debug.yaml", metavar="YAML_FILE",
                        help="Run in debug mode with YAML configuration (default: debug.yaml)")
    parser.add_argument("--tree", type=str, metavar="TREE_NAME",
                        help="Execute a single behavior tree with an empty payload.")
    parser.add_argument("--list-trees", action="store_true",
                        help="List available behavior trees and exit.")
    args = parser.parse_args(args_without_ros[1:])

    if args.list_trees:
        available_trees = ["CompetitionTree", "MainTree", "VisionCom",
                           "Navigation", "OnlyManipulation", "test"]
        print("\n----- Available Behavior Trees -----\n")
        for tree in available_trees:
            print(f"  - {tree}")
        print()
        return

    executor   = SingleThreadedExecutor()
    tree_client = ExecuteTreeClient()
    executor.add_node(tree_client)

    # --- DIRECT TREE EXECUTION MODE ---
    if args.tree:
        send_and_wait(tree_client, executor, args.tree, json.dumps({}))
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    # --- YAML DEBUG MODE ---
    if args.debug:
        yaml_file = args.debug if isinstance(args.debug, str) else "debug.yaml"
        config    = load_debug_yaml(yaml_file)

        if not config:
            print("Error: Failed to load debug YAML. Aborting.")
            tree_client.destroy_node()
            rclpy.shutdown()
            return

        print("\n----- Running in YAML DEBUG mode -----\n")

        name_to_id_map  = create_name_to_id_mapping()
        challenge       = config.get("challenge", {})
        challenge_type  = challenge.get("type", "DEBUG")
        prep_time       = challenge.get("prep_time")
        exec_time       = challenge.get("exec_time")
        loop_tables     = challenge.get("loop", False)
        tables_config   = config.get("tables", [])

        if not tables_config:
            print("Error: No tables defined in YAML configuration. Aborting.")
            tree_client.destroy_node()
            rclpy.shutdown()
            return

        print("================= Challenge Summary =================")
        print(f"Challenge Type   : {challenge_type}")
        print(f"Tables Involved  : {len(tables_config)}")
        if prep_time is not None:
            print(f"Preparation Time : {prep_time} seconds")
        if exec_time is not None:
            print(f"Execution Time   : {exec_time} seconds")
        print(f"Loop Tables      : {loop_tables}")
        print("=====================================================\n")

        for i, table_config in enumerate(tables_config, 1):
            table_name    = table_config.get("name", f"TABLE_{i}")
            pick_objects  = table_config.get("pick_objects", [])
            place_objects = table_config.get("place_objects", [])

            print(f"\tTable: {table_name}  |  Type: {get_table_type(table_name)}")
            print(f"  \tPick:  {', '.join(map(str, pick_objects)) if pick_objects else 'None'}")

            if place_objects:
                place_desc = [
                    f"{p.get('name', p.get('id', 'UNKNOWN'))} -> {p.get('drop_location', table_name)}"
                    for p in place_objects
                ]
                print(f"  \tPlace: {', '.join(place_desc)}")
            else:
                print("  \tPlace: None")

            if table_config.get("current_stored_objects") is not None:
                print(f"  \t[Override] current_stored_objects: {table_config['current_stored_objects']}")
            print()

        print("Starting execution sequence...\n")
        current_stored_objects = {"storage_1": [], "storage_2": [], "storage_3": []}

        def execute_tables():
            nonlocal current_stored_objects
            for i, table_config in enumerate(tables_config, 1):
                table_name    = table_config.get("name", f"TABLE_{i}")
                table_type    = get_table_type(table_name)
                pick_objects  = table_config.get("pick_objects", [])
                place_objects = table_config.get("place_objects", [])
                behavior_tree = table_config.get("behavior_tree", "OnlyManipulation")
                table_stored  = table_config.get("current_stored_objects")

                # Handle current_stored_objects override from YAML
                if table_stored is not None:
                    if not isinstance(table_stored, list):
                        print(f"Error: current_stored_objects for table '{table_name}' must be a list. Skipping table.")
                        continue

                    yaml_stored = {"storage_1": [], "storage_2": [], "storage_3": []}
                    valid = True

                    for storage_entry in table_stored:
                        if not isinstance(storage_entry, dict) or len(storage_entry) != 1:
                            print(f"Error: Invalid storage entry format in '{table_name}': {storage_entry}")
                            valid = False
                            break

                        storage_key, obj_name = next(iter(storage_entry.items()))

                        if storage_key not in ("storage_1", "storage_2", "storage_3"):
                            print(f"Error: Invalid storage key '{storage_key}' in '{table_name}'.")
                            valid = False
                            break

                        if not isinstance(obj_name, str) or obj_name not in name_to_id_map:
                            print(f"Error: Unknown object name '{obj_name}' in current_stored_objects for '{table_name}'.")
                            print(f"Valid names: {sorted(name_to_id_map.keys())}")
                            valid = False
                            break

                        yaml_stored[storage_key] = [name_to_id_map[obj_name]]

                    if not valid:
                        print(f"Skipping table '{table_name}' due to invalid current_stored_objects.")
                        continue

                    current_stored_objects = yaml_stored
                    print(f"Overriding stored objects for '{table_name}': {current_stored_objects}")

                elif i == 1:
                    current_stored_objects = {"storage_1": [], "storage_2": [], "storage_3": []}

                pick_ids  = convert_objects_to_ids(pick_objects, name_to_id_map, f"pick at {table_name}")
                place_ids = convert_place_objects_to_ids(place_objects, name_to_id_map, f"place at {table_name}")

                payload = {
                    "table":                  table_name,
                    "table_type":             table_type,
                    "pick_objects":           pick_ids,
                    "place_objects":          place_ids,
                    "current_stored_objects": current_stored_objects
                }

                result, updated_stored = send_and_wait(
                    tree_client, executor, behavior_tree, json.dumps(payload), print_tree_name=False
                )

                if result is None:
                    print(f"Warning: No result from behavior tree for table '{table_name}'. Continuing.")
                elif updated_stored:
                    current_stored_objects = updated_stored

                print(f"Step {i} completed.\n")

        if loop_tables:
            print("Loop mode enabled. Press Ctrl+C to stop.\n")
            try:
                loop_count = 1
                while True:
                    print(f"========== Loop Iteration {loop_count} ==========\n")
                    execute_tables()
                    print(f"Loop iteration {loop_count} completed. Restarting...\n")
                    loop_count += 1
            except KeyboardInterrupt:
                print("\nLoop interrupted by user.")
        else:
            execute_tables()
            print("All YAML debug operations completed.")

        tree_client.destroy_node()
        rclpy.shutdown()
        return

    # --- ROSBAG MODE ---
    print("\n----- Running in ROSBAG mode -----\n")

    subscriber = ROS2Subscriber("rosbag_handler", "rosbag_data", String)
    executor.add_node(subscriber)

    print("Waiting for rosbag message...")
    while subscriber.received_message is None and rclpy.ok():
        executor.spin_once(timeout_sec=0.1)

    if subscriber.received_message is None:
        print("Error: No rosbag message received. Aborting.")
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    raw_data = subscriber.received_message.data

    if not raw_data or not raw_data.strip():
        print("Error: Received empty rosbag message. Aborting.")
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    rosbag_parser  = RosbagParser(raw_data)
    task_data_list = rosbag_parser.parse_tasks()

    if not task_data_list:
        print("Error: Failed to parse task data from rosbag message.")
        print("Ensure the rosbag contains a valid atwork_commander_msgs::Task message with WS workstations.")
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    task = task_data_list[0]

    if not task.get("arena_start_state") and not task.get("arena_target_state"):
        print("Error: Parsed task contains no WS workstation data. Aborting.")
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    # Extract metadata
    type_match      = re.search(r"type='([^']+)',\s*id=\d+", raw_data)
    challenge_type  = type_match.group(1) if type_match else "UNKNOWN"

    prep_time_match = re.search(r"prep_time=builtin_interfaces__msg__Duration\(sec=(\d+)", raw_data)
    exec_time_match = re.search(r"exec_time=builtin_interfaces__msg__Duration\(sec=(\d+)", raw_data)
    prep_time       = int(prep_time_match.group(1)) if prep_time_match else None
    exec_time       = int(exec_time_match.group(1)) if exec_time_match else None

    pick_place_data = task.get("pick_place_data", {})
    pick_dict       = pick_place_data.get("pick_dict", {})
    place_dict      = pick_place_data.get("place_dict", {})
    all_tables      = set(pick_dict.keys()) | set(place_dict.keys())

    if not all_tables:
        print("Error: No WS workstation pick or place operations found in parsed task. Aborting.")
        tree_client.destroy_node()
        rclpy.shutdown()
        return

    print("\n================= Challenge Summary =================")
    print(f"Challenge Type   : {challenge_type}")
    print(f"Tables Involved  : {len(all_tables)}")
    if prep_time is not None:
        print(f"Preparation Time : {prep_time} seconds")
    if exec_time is not None:
        print(f"Execution Time   : {exec_time} seconds")
    print("=====================================================\n")

    for table_name in sorted(all_tables):
        pick_objs  = pick_dict.get(table_name, [])
        place_objs = place_dict.get(table_name, [])

        if not pick_objs and not place_objs:
            continue

        print(f"\tTable: {table_name}  |  Type: {get_table_type(table_name)}")

        if pick_objs:
            pick_names = [rosbag_parser.object_type_dict.get(obj_id, 'UNKNOWN') for obj_id in pick_objs]
            print(f"  \tPick:  {', '.join(pick_names)}")
        else:
            print("  \tPick:  None")

        if place_objs:
            place_desc = [
                f"{rosbag_parser.object_type_dict.get(p['id'], 'UNKNOWN')} -> {p['drop_location']}"
                for p in place_objs
            ]
            print(f"  \tPlace: {', '.join(place_desc)}")
        else:
            print("  \tPlace: None")
        print()

    execute_rosbag_tables(tree_client, executor, pick_dict, place_dict, rosbag_parser)

    print("Rosbag task execution completed.")
    tree_client.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
