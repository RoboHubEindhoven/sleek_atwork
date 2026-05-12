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

import re

class RosbagParser:
    """
    Rosbag->text parser for atwork_commander_msgs::Task content.
    Parses arena_start_state and arena_target_state into structured lists
    of workstations with objects and pick_objects.

    Supports basic BTT and BMT tasks with standard WS workstations only.
    """

    def __init__(self, input_string):
        self.input_string = input_string or ""
        self.task_data_list = []

        # Tolerant regex for object entries inside a Workstation objects=[ ... ] block
        self.object_entry_re = re.compile(
            r"atwork_commander_msgs__msg__Object\("
            r"object=(?P<obj>\d+),\s*"
            r"target=(?P<target>-?\d+),\s*"
            r"decoy=(?P<decoy>True|False)"
            r".*?pose=geometry_msgs__msg__Pose(?:Stamped)?",
            re.DOTALL
        )

        # Regex to capture workstation name
        self.workstation_header_re = re.compile(
            r"name='(?P<name>[^']+)',\s*type='(?P<type>[^']+)'"
        )

        # Standard competition objects (BTT/BMT only)
        self.object_type_dict = {
            11: 'F20_20_B', 12: 'F20_20_G', 13: 'S40_40_B', 14: 'S40_40_G',
            15: 'M20_100',  16: 'M20',       17: 'M30',       18: 'R20',
            20: 'Axis2',    21: 'Bearing2',   22: 'Housing',   23: 'Motor2',
            24: 'Spacer',   25: 'Screwdriver',26: 'Wrench',    27: 'Drill',  28: 'AllenKey',
        }

    def _is_valid_workstation(self, name):
        """Only accept basic WS workstations."""
        return name.startswith("WS")

    def _parse_objects_block(self, objects_block):
        """
        Find all object entries inside a Workstation objects block.
        Returns list of object dicts with id, code, type, target, decoy.
        Skips any object code not in the standard object dictionary.
        """
        objs = []
        if not objects_block:
            return objs

        for m in self.object_entry_re.finditer(objects_block):
            try:
                code   = int(m.group("obj"))
                target = int(m.group("target"))
                decoy  = m.group("decoy") == "True"
            except Exception:
                continue

            # Skip objects not in the standard dictionary
            if code not in self.object_type_dict:
                continue

            objs.append({
                "id":     code,
                "code":   code,
                "type":   self.object_type_dict[code],
                "target": target,
                "decoy":  decoy,
                "pose":   None,
            })

        return objs

    def _process_arena_state(self, arena_state_str):
        """
        Process a full arena_state string into a list of workstation dicts.
        Only WS workstations are included.
        Each workstation contains: name, type, objects, pick_objects.
        """
        if not arena_state_str:
            return []

        workstations = []
        search_token = "atwork_commander_msgs__msg__Workstation("
        pos = 0

        while True:
            idx = arena_state_str.find(search_token, pos)
            if idx == -1:
                break

            start_idx = idx + len(search_token)
            depth = 1
            i = start_idx
            while i < len(arena_state_str) and depth > 0:
                ch = arena_state_str[i]
                if ch == "(":
                    depth += 1
                elif ch == ")":
                    depth -= 1
                i += 1

            block = arena_state_str[start_idx:i - 1]
            pos = i

            header_match = self.workstation_header_re.search(block)
            if not header_match:
                continue

            name    = header_match.group("name")
            ws_type = header_match.group("type")

            # Only process basic WS workstations
            if not self._is_valid_workstation(name):
                continue

            objects_substr = ""
            objs_start_idx = block.find("objects=[")
            if objs_start_idx != -1:
                j = objs_start_idx + len("objects=[")
                depth_br = 1
                while j < len(block) and depth_br > 0:
                    ch = block[j]
                    if ch == "[":
                        depth_br += 1
                    elif ch == "]":
                        depth_br -= 1
                    j += 1
                objects_substr = block[objs_start_idx:j]

            objects   = self._parse_objects_block(objects_substr)
            pick_objs = [o["code"] for o in objects]

            workstations.append({
                "name":         name,
                "type":         ws_type,
                "objects":      objects,
                "pick_objects": pick_objs,
            })

        return workstations

    def parse_tasks(self):
        """
        Parse Task(...) entries from the full input_string.
        Returns list of dicts with type, arena_start_state, arena_target_state,
        pick_place_data and raw fields.
        Returns empty list if parsing fails.
        """
        self.task_data_list = []

        task_start = self.input_string.find("atwork_commander_msgs__msg__Task(")
        if task_start == -1:
            return self.task_data_list

        start_pos = self.input_string.find("arena_start_state=[", task_start)
        if start_pos == -1:
            return self.task_data_list

        start_content_pos = start_pos + len("arena_start_state=[")
        depth = 1
        i = start_content_pos
        while i < len(self.input_string) and depth > 0:
            if self.input_string[i] == '[':
                depth += 1
            elif self.input_string[i] == ']':
                depth -= 1
            i += 1
        start_block = self.input_string[start_content_pos:i - 1]

        target_pos = self.input_string.find("arena_target_state=[", i)
        if target_pos == -1:
            return self.task_data_list

        target_content_pos = target_pos + len("arena_target_state=[")
        depth = 1
        j = target_content_pos
        while j < len(self.input_string) and depth > 0:
            if self.input_string[j] == '[':
                depth += 1
            elif self.input_string[j] == ']':
                depth -= 1
            j += 1
        target_block = self.input_string[target_content_pos:j - 1]

        parsed_start  = self._process_arena_state(start_block)
        parsed_target = self._process_arena_state(target_block)

        tmatch    = re.search(r"type='([^']+)'", self.input_string)
        task_type = tmatch.group(1) if tmatch else None

        pick_place_data = self._process_pick_place_data(parsed_start, parsed_target)

        self.task_data_list.append({
            "type":               task_type,
            "arena_start_state":  parsed_start,
            "arena_target_state": parsed_target,
            "pick_place_data":    pick_place_data,
            "raw":                self.input_string[task_start:j]
        })

        return self.task_data_list

    def _process_pick_place_data(self, start_state, target_state):
        """
        Process start and target states to determine pick/place operations.

        Returns:
            dict: {
                "pick_dict":  {table_name: [object_ids]},
                "place_dict": {table_name: [{"id": obj_id, "drop_location": location}]}
            }
        """
        pick_dict  = {}
        place_dict = {}

        # --- PICK OPERATIONS ---
        for table in start_state:
            pick_objs = [o["code"] for o in table.get("objects", [])]
            if pick_objs:
                pick_dict[table["name"]] = pick_objs

        # --- PLACE OPERATIONS ---
        for table in target_state:
            for obj in table.get("objects", []):
                obj_code      = obj["code"]
                drop_location = table["name"]

                existing   = place_dict.get(table["name"], [])
                duplicate  = any(
                    e["id"] == obj_code and e["drop_location"] == drop_location
                    for e in existing
                )
                if not duplicate:
                    place_dict.setdefault(table["name"], []).append({
                        "id":            obj_code,
                        "drop_location": drop_location
                    })

        return {"pick_dict": pick_dict, "place_dict": place_dict}
