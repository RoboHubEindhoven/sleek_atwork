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

def test_parser_edge_cases():
    """
    Test parser with challenging edge cases:
    1. Same object from same table to different destinations
    2. Same object from different tables to same destination  
    3. Same object from different tables to different destinations
    """
    from .rosbag_parser_class import RosbagParser
    
    # Create a synthetic test case with multiple edge cases
    test_data = """
    atwork_commander_msgs__msg__Task(
        arena_start_state=[
            atwork_commander_msgs__msg__Workstation(
                objects=[
                    atwork_commander_msgs__msg__Object(object=15, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=15, target=61, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=16, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped())
                ], name='WS01', type='05'
            ),
            atwork_commander_msgs__msg__Workstation(
                objects=[
                    atwork_commander_msgs__msg__Object(object=15, target=41, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=14, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped())
                ], name='WS02', type='05'
            )
        ],
        arena_target_state=[
            atwork_commander_msgs__msg__Workstation(
                objects=[
                    atwork_commander_msgs__msg__Object(object=40, target=0, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=15, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=16, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=14, target=40, decoy=False, pose=geometry_msgs__msg__PoseStamped())
                ], name='WS03', type='05'
            ),
            atwork_commander_msgs__msg__Workstation(
                objects=[
                    atwork_commander_msgs__msg__Object(object=41, target=0, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=15, target=41, decoy=False, pose=geometry_msgs__msg__PoseStamped())
                ], name='WS04', type='05'
            ),
            atwork_commander_msgs__msg__Workstation(
                objects=[
                    atwork_commander_msgs__msg__Object(object=61, target=0, decoy=False, pose=geometry_msgs__msg__PoseStamped()),
                    atwork_commander_msgs__msg__Object(object=15, target=61, decoy=False, pose=geometry_msgs__msg__PoseStamped())
                ], name='PP01', type='PP'
            )
        ],
        type='TEST'
    )
    """
    
    print("\n=== EDGE CASE TEST ===")
    print("Testing scenarios:")
    print("1. Object 15 from WS01 → RED_CONTAINER (target=40) at WS03")
    print("2. Object 15 from WS01 → M20_100_F cavity (target=61) at PP01") 
    print("3. Object 15 from WS02 → BLUE_CONTAINER (target=41) at WS04")
    print("4. Object 16 from WS01 → RED_CONTAINER (target=40) at WS03")
    print("5. Object 14 from WS02 → RED_CONTAINER (target=40) at WS03")
    print("========================\n")
    
    parser = RosbagParser(test_data)
    tasks = parser.parse_tasks()
    
    if not tasks:
        print("❌ No tasks parsed!")
        return False
    
    pick_place_data = tasks[0].get("pick_place_data", {})
    place_dict = pick_place_data.get("place_dict", {})
    
    print("Results:")
    for table, places in place_dict.items():
        print(f"  {table}: {places}")
    
    # Expected results
    expected = {
        'WS03': [
            {'id': 15, 'drop_location': 'CONTAINER_RED'},
            {'id': 16, 'drop_location': 'CONTAINER_RED'}, 
            {'id': 14, 'drop_location': 'CONTAINER_RED'}
        ],
        'WS04': [
            {'id': 15, 'drop_location': 'CONTAINER_BLUE'}
        ],
        'PP01': [
            {'id': 15, 'drop_location': 'M20_100_F'}
        ]
    }
    
    # Verify results
    success = True
    for table, expected_places in expected.items():
        if table not in place_dict:
            print(f"Missing table {table}")
            success = False
            continue
            
        actual_places = place_dict[table]
        if len(actual_places) != len(expected_places):
            print(f"{table}: Expected {len(expected_places)} places, got {len(actual_places)}")
            success = False
            continue
            
        for expected_place in expected_places:
            if expected_place not in actual_places:
                print(f"{table}: Missing {expected_place}")
                success = False
    
    if success:
        print("All edge cases handled correctly!")
        print("Same object from same table to different destinations: PASS")
        print("Same object from different tables to same destination: PASS") 
        print("Same object from different tables to different destinations: PASS")
    else:
        print("Some edge cases failed!")

    return success

if __name__ == "__main__":
    test_parser_edge_cases()