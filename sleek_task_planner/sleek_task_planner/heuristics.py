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

import numpy as np
import random
import math
import yaml

def greedy_capacity_route(home_node, objects, distance_matrix, capacity=3, table_names=None, table_poses=None, start_pose=None, end_pose=None, use_annealing_if_better=True):
    remaining = set(o['id'] for o in objects)
    pickup_of = {o['id']: o['pickup_node'] for o in objects}
    deliver_of = {o['id']: o['delivery_node'] for o in objects}
    current_node = home_node  # home_node should be a table name, e.g. "WS06"
    truck = set()
    route = []

    while remaining:
        step = {"table": current_node, "object_ids": {"pick": [], "place": []}}
        did_something = False

        # Attempt to deliver if truck has items
        deliverable = [oid for oid in truck if oid in remaining and deliver_of[oid] != current_node]
        if deliverable:
            # Find the closest delivery
            nearest = min(deliverable, key=lambda oid: distance_matrix[table_index[current_node]][table_index[deliver_of[oid]]])
            dest = deliver_of[nearest]
            current_node = dest
            to_deliver = [oid for oid in truck if deliver_of[oid] == dest and oid in remaining]
            for oid in to_deliver:
                step["object_ids"]["place"].append(oid)
                truck.remove(oid)
                remaining.remove(oid)
            did_something = True

        # If nothing to deliver or still space, try to pick
        if not did_something and len(truck) < capacity:
            pickable = [oid for oid in remaining if oid not in truck and pickup_of[oid] == current_node]
            if pickable:
                # Pick all available at current node (up to capacity)
                to_pick = [oid for oid in pickable if len(truck) < capacity]
                for oid in to_pick:
                    step["object_ids"]["pick"].append(oid)
                    truck.add(oid)
                did_something = True

        if did_something:
            step["table"] = current_node
            route.append(step)
        else:
            # Emergency break (shouldn't happen)
            break

    # Final step: if anything left in truck, deliver
    for oid in list(truck):
        route.append({
            "table": deliver_of[oid],
            "object_ids": {
                "pick": [],
                "place": [oid]
            }
        })
        truck.remove(oid)

    route = merge_steps_by_table(route, table_names, capacity)

    return merge_consecutive_steps(route)


def simulated_annealing_route(old_route, home_node, objects, distance_matrix, capacity=3,
                              table_names=None, table_poses=None,
                              start_pose=None, end_pose=None,
                              max_iter=50000, initial_temp=100.0, cooling_rate=0.999):
                              
    def total_cost(route):
        return compute_route_efficiency(route, objects, distance_matrix, table_names)


    def generate_route_neighbor(route):
        new_route = route[:]
        if len(new_route) < 2:
            return new_route  # No swap possible
        i, j = sorted(random.sample(range(len(new_route)), 2))
        new_route[i], new_route[j] = new_route[j], new_route[i]
        return new_route


    def is_valid_route(route, objects, capacity):
        truck = set()
        delivered = set()
        picked = set()
        load = 0

        deliveries = {o['id']: o['delivery_node'] for o in objects}
        pickups = {o['id']: o['pickup_node'] for o in objects}

        for step in route:
            pick_ids = step["object_ids"].get("pick", [])
            place_ids = step["object_ids"].get("place", [])

            for oid in pick_ids:
                if oid in picked:
                    return False  # duplicate pick
                if oid in delivered:
                    return False  # delivered before picked
                picked.add(oid)
                truck.add(oid)
                load += 1
                if load > capacity:
                    return False

            for oid in place_ids:
                if oid not in truck:
                    return False  # placing something not in truck
                truck.remove(oid)
                delivered.add(oid)
                load -= 1

        return True

    # Start with greedy route
    current_route = old_route
    best_route = current_route[:]
    temp = initial_temp

    current_cost = float(total_cost(current_route))
    best_cost = current_cost

    for i in range(max_iter):
        candidate_route = generate_route_neighbor(current_route)
        if not is_valid_route(candidate_route, objects, capacity):
            continue

        candidate_cost = float(total_cost(candidate_route))
        delta = candidate_cost - current_cost
        accept = delta < 0 or random.random() < math.exp(-delta / temp)

        if accept:
            current_route = candidate_route
            current_cost = candidate_cost

            if current_cost < best_cost:
                best_route = candidate_route
                best_cost = candidate_cost

        temp *= cooling_rate
        if temp < 1e-3:
            break

        # if i % 500 == 0:
            # print(f"[SA] Iteration {i}, Temp: {temp:.4f}, Best Cost: {best_cost:.2f}")


    return merge_consecutive_steps(best_route)


def compute_route_efficiency(route, objects, distance_matrix, table_names, alpha=1.5, beta=5.0):
    # Basic step + distance cost
    base_cost = compute_route_cost(route, distance_matrix, table_names, alpha=alpha)

    # Estimate "load × travel"
    table_to_idx = {v: k for k, v in table_names.items()}
    load = 0
    load_distance = 0
    last_idx = None

    for step in route:
        idx = table_to_idx[step['table']]
        if last_idx is not None:
            dist = distance_matrix[last_idx][idx]
            load_distance += load * dist
        # Adjust load after move
        load += len(step['object_ids'].get('pick', []))
        load -= len(step['object_ids'].get('place', []))
        last_idx = idx

    efficiency_bonus = beta * (load_distance / (np.sum(distance_matrix) + 1e-5))

    return float(base_cost - efficiency_bonus)


def compute_route_cost(route, distance_matrix, table_names, alpha=1.5):
    if not route:
        return 0.0

    # Map table name back to index
    table_to_idx = {v: k for k, v in table_names.items()}

    total_distance = 0.0
    total_steps = len(route)

    def get_idx(table):
        return table_to_idx.get(table, None)

    last_idx = get_idx(route[0]['table'])
    for step in route[1:]:
        curr_idx = get_idx(step['table'])
        if last_idx is not None and curr_idx is not None:
            total_distance += distance_matrix[last_idx][curr_idx]
        last_idx = curr_idx

    return alpha * total_steps + total_distance

def merge_consecutive_steps(route):
    """
    Merge consecutive operations at the same table by combining picks and places.
    Assumes steps are already valid and constraints have been checked.
    """
    if not route:
        return []

    merged_route = []
    prev_step = route[0]

    for step in route[1:]:
        if step["table"] == prev_step["table"]:
            # Merge picks and places
            prev_step["object_ids"]["pick"].extend(step["object_ids"].get("pick", []))
            prev_step["object_ids"]["place"].extend(step["object_ids"].get("place", []))
        else:
            merged_route.append(prev_step)
            prev_step = step

    merged_route.append(prev_step)  # Don't forget the last one
    return merged_route


def merge_steps_by_table(route, table_names, capacity):
    """
    Merges consecutive pick/place actions at the same table
    """
    node_name = lambda i: table_names[i] if i in table_names else f"WS{i}"
    merged_route = []
    in_truck = set()
    i = 0   
    while i < len(route):
        step = route[i]
        table = node_name(step["table"])
        pick_ids = list(step["pick"])  # Make a copy
        place_ids = [obj_id for obj_id in step["place"] if obj_id in in_truck]

        # Look ahead to next step
        while i + 1 < len(route):
            next_step = route[i + 1]
            if "node" not in next_step:
                break  # Only process raw steps, skip high-level annotations

            next_table = node_name(next_step["table"])
            if next_table != table:
                break

            next_picks = next_step["pick"]
            next_places = [obj_id for obj_id in next_step["place"] if obj_id in in_truck]
            projected_truck = len(in_truck) - len(next_places) + len(next_picks)

            if all(obj in in_truck for obj in next_step["place"]) and projected_truck <= capacity:
                pick_ids.extend(next_picks)
                place_ids.extend(next_places)
                i += 1
            else:
                break

        # Update truck contents
        for obj_id in pick_ids:
            in_truck.add(obj_id)
        for obj_id in place_ids:
            in_truck.discard(obj_id)

        merged_route.append({
            "table": table,
            "object_ids": {
                "pick": pick_ids,
                "place": place_ids
            }
        })

        i += 1

    return merged_route


def load_table_positions(yaml_path):
    with open(yaml_path, 'r') as f:
        raw_data = yaml.safe_load(f)

    table_positions = {}
    start_pose = raw_data.get("start_pose", {}).get("position", [0, 0, 0])
    end_pose = raw_data.get("end_pose", {}).get("position", [0, 0, 0])

    for table, data in raw_data.items():
        if "main_pose" in data:
            table_positions[table] = data["main_pose"]["position"]

    return table_positions, start_pose, end_pose

def build_objects(arena_start_state, arena_target_state, table_index):
    obj_info = {}

    # First: get pickup location
    for table in arena_start_state:
        table_name = table["name"]
        for obj in table.get("objects", []):
            obj_id = obj["id"]
            obj_info[obj_id] = {"pickup_node": table_name}

    # Then: get delivery location
    for table in arena_target_state:
        for obj in table.get("objects", []):
            obj_id = obj["id"]
            if obj_id not in obj_info:
                obj_info[obj_id] = {}
            obj_info[obj_id]["delivery_node"] = table_name

    # Build final object list
    objects = []
    for obj_id, info in obj_info.items():
        if "pickup_node" in info and "delivery_node" in info:
            objects.append({
                "id": obj_id,
                "pickup_node": info["pickup_node"],
                "delivery_node": info["delivery_node"]
            })
    return objects


import matplotlib.pyplot as plt
from collections import defaultdict
import itertools

def plot_route(route, table_poses, start_pose, end_pose):
    fig, ax = plt.subplots(figsize=(30, 40))

    # Convert poses to X, Y
    start_xy = start_pose[:2]
    end_xy = end_pose[:2]

    # Draw start (green) and end (blue)
    ax.scatter(*start_xy, c="green", s=120, label="Start", zorder=4)
    ax.text(start_xy[0] + 1.0, start_xy[1] + 0.5, "Start", fontsize=10, color='green', weight='bold')

    ax.scatter(*end_xy, c="blue", s=120, label="End", zorder=4)
    ax.text(end_xy[0] + 1.0, end_xy[1] + 0.5, "End", fontsize=10, color='blue', weight='bold')


    # Color cycle
    colors = plt.cm.get_cmap('tab10', len(route))
    color_cycle = itertools.cycle([colors(i) for i in range(10)])

    # Track node annotations
    node_annotations = defaultdict(list)

        # Draw arrow from start to first node
    if route:
        first_pos = table_poses[route[0]["table"]][:2]
        ax.annotate("",
                    xy=first_pos, xytext=start_xy,
                    arrowprops=dict(arrowstyle="->", color='gray', lw=2.0, linestyle='dashed'))

    # Draw arrow from last node to end
    if route:
        last_pos = table_poses[route[-1]["table"]][:2]
        ax.annotate("",
                    xy=end_xy, xytext=last_pos,
                    arrowprops=dict(arrowstyle="->", color='gray', lw=2.0, linestyle='dashed'))


    # Track positions
    prev_pos = None
    for i, step in enumerate(route):
        table = step["table"]
        x, y = table_poses[table][:2]
        pos = (x, y)
        color = next(color_cycle)

        # Draw arrow from previous node
        if prev_pos is not None:
            ax.annotate("",
                        xy=pos, xytext=prev_pos,
                        arrowprops=dict(arrowstyle="->", color=color, lw=2.0))

        prev_pos = pos

        # Create pick/place text line
        pick = step["object_ids"].get("pick", [])
        place = step["object_ids"].get("place", [])
        label_line = ""
        if pick:
            label_line += f"Pick: {pick} "
        if place:
            label_line += f"Place: {place}"
        if label_line:
            node_annotations[table].append((label_line.strip(), color))

        # Draw node
        ax.scatter(x, y, c="red", s=100, zorder=3)

        # Add table name to the right
        ax.text(x - 7.4, y + 1.5, table, fontsize=10, color='black', weight='bold', verticalalignment='center')

    # Render all annotations
    for table, annotations in node_annotations.items():
        x, y = table_poses[table][:2]
        for idx, (text, color) in enumerate(annotations):
            offset_y = -2.5 * idx - 2  # space between lines
            ax.text(x + 2.05, y + offset_y, text,
                    fontsize=9, color=color, verticalalignment='top')

    ax.set_title("Task Planner Route")
    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.grid(True)
    plt.axis('equal')
    plt.tight_layout()
    plt.show()
    plt.close(fig)

def benchmark_routes(objects, distance_matrix, table_names, table_poses, start_pose, end_pose, capacity=3, iterations=10):
    greedy_costs = []
    sa_costs = []

    for i in range(iterations):
        route_greedy = greedy_capacity_route(
            home_node=0, objects=objects, distance_matrix=distance_matrix,
            capacity=capacity, table_names=table_names, table_poses=table_poses,
            start_pose=start_pose, end_pose=end_pose
        )
        cost_greedy = compute_route_cost(route_greedy, distance_matrix, table_names)
        greedy_costs.append(cost_greedy)

        route_sa = simulated_annealing_route(
            old_route=route_greedy, home_node=0, objects=objects, distance_matrix=distance_matrix,
            capacity=capacity, table_names=table_names, table_poses=table_poses,
            start_pose=start_pose, end_pose=end_pose
            )
        cost_sa = compute_route_cost(route_sa, distance_matrix, table_names)
        sa_costs.append(cost_sa)

        print(f"Iteration {i+1:02d}: Greedy Cost = {cost_greedy:.2f}, SA Cost = {cost_sa:.2f}, Δ = {cost_greedy - cost_sa:.2f}")

    print("\n--- Averages ---")
    print(f"Average Greedy Cost: {sum(greedy_costs)/iterations:.2f}")
    print(f"Average SA Cost:     {sum(sa_costs)/iterations:.2f}")
    print(f"Average Δ (Greedy - SA): {(sum(greedy_costs) - sum(sa_costs)) / iterations:.2f}")

def create_optimized_route(global_task, yaml_file_path, capacity = 3):
    table_poses, start_pose, end_pose = load_table_positions(yaml_file_path)
    table_index = {name: i for i, name in enumerate(table_poses)}   # Create index for table names
    table_names = {i: name for name, i in table_index.items()} 
    poses = list(table_poses.values())  # list of [x, y, z]
    n = len(poses)
    distance_matrix = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            distance_matrix[i][j] = np.linalg.norm(np.array(poses[i][:2]) - np.array(poses[j][:2]))

    objects = build_objects(arena_start_state=global_task["arena_start_state"], arena_target_state=global_task["arena_target_state"], table_index=table_index)

    route_greedy = greedy_capacity_route(home_node=0, objects=objects, distance_matrix=distance_matrix, capacity=capacity, table_names=table_names, table_poses=table_poses, start_pose=start_pose, end_pose=end_pose)

    if len(route_greedy) < 2:
        optimized_route = route_greedy
    else:
        optimized_route = simulated_annealing_route(
            old_route=route_greedy, home_node=0, objects=objects, distance_matrix=distance_matrix,
            capacity=capacity, table_names=table_names, table_poses=table_poses,
            start_pose=start_pose, end_pose=end_pose
            )
              
    # Append final task step to drive to end_pose
    optimized_route.append({
        "table": "end_pose",  # or something like "END_POSE"
        "object_ids": {
            "pick": [],
            "place": []
        },
        "current_stored_objects": {
            "storage_1": [],
            "storage_2": [],
            "storage_3": []
        }
    })

    return optimized_route
    

if __name__ == "__main__":
    # Example usage
    objects = [
        {"id": 13, "pickup_node": 0, "delivery_node": 1},
        {"id": 10, "pickup_node": 0, "delivery_node": 2},
        {"id": 12, "pickup_node": 0, "delivery_node": 2},
        {"id": 2, "pickup_node": 1, "delivery_node": 0},
        {"id": 8, "pickup_node": 1, "delivery_node": 0},
        {"id": 7, "pickup_node": 1, "delivery_node": 2},
        {"id": 19, "pickup_node": 2, "delivery_node": 1},
        {"id": 17, "pickup_node": 2, "delivery_node": 1}
    ]
    table_poses, start_pose, end_pose = load_table_positions("sleek_behavior_tree/config/table_poses_RC025.yaml")
    table_index = {name: i for i, name in enumerate(table_poses)}   # Create index for table names
    table_names = {i: name for name, i in table_index.items()} 

    poses = list(table_poses.values())  # list of [x, y, z]
    n = len(poses)
    distance_matrix = np.zeros((n, n))

    for i in range(n):
            for j in range(n):
                distance_matrix[i][j] = np.linalg.norm(np.array(poses[i][:2]) - np.array(poses[j][:2]))

    table_indices = {v: k for k, v in table_names.items()}


    route_greedy = greedy_capacity_route(home_node=0, objects=objects, distance_matrix=distance_matrix, capacity=3, table_names=table_names, table_poses=table_poses, start_pose=start_pose, end_pose=end_pose)

    print("\n--- Greedy route ---\n")
    for step in route_greedy:
        print(step)

    greedy_cost = compute_route_cost(route_greedy, distance_matrix, table_names)
    greedy_length = len(route_greedy)
    greedy_distance = sum(distance_matrix[table_indices[step['table']]][table_indices[route_greedy[i + 1]['table']]] for i, step in enumerate(route_greedy[:-1]))
    print(f"\n\t--------------- Results ---------------",f"\ntotal actions:\t{greedy_length}",f"\ntotal distance:\t{greedy_distance:.2f}",f"\ntotal cost:\t{greedy_cost:.2f}\n")

    # plot_route(route_greedy, table_poses, start_pose=start_pose, end_pose=end_pose)


    print("\n--- Simulated Annealing route ---\n")
    route_annealing = simulated_annealing_route(old_route=route_greedy, capacity=3, objects=objects, distance_matrix=distance_matrix, home_node=0, table_names=table_names, table_poses=table_poses, start_pose=start_pose, end_pose=end_pose)
    for step in route_annealing:
        print(step)

    annealing_cost = compute_route_cost(route_annealing, distance_matrix, table_names)
    annealing_length = len(route_annealing)
    annealing_distance = sum(distance_matrix[table_indices[step['table']]][table_indices[route_annealing[i + 1]['table']]] for i, step in enumerate(route_annealing[:-1]))

    print(f"\n\t--------------- Results ---------------",f"\ntotal actions:\t{annealing_length}",f"\ntotal distance:\t{annealing_distance:.2f}",f"\ntotal cost:\t{annealing_cost:.2f}\n")

    # plot_route(route_annealing, table_poses, start_pose=start_pose, end_pose=end_pose)

    # benchmark_routes(objects, distance_matrix, table_names, table_poses, start_pose, end_pose, capacity=3, iterations=10)

    print(f"\n\t------------ Optimazition -------------\nGreedy: {greedy_cost:.2f}, Annealing: {annealing_cost:.2f}, Δ = {greedy_cost - annealing_cost:.2f}")

    plot_route(route_annealing, table_poses, start_pose=start_pose, end_pose=end_pose)



