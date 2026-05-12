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

import matplotlib.pyplot as plt
import matplotlib.patches as patches
import json

# Simulate scanned object input (JSON string)
scanned_objects = json.loads("""
[
    {"id": 1, "position": {"x": 0.12, "y": 0.25}},
    {"id": 5, "position": {"x": 0.2, "y": -0.19}},
    {"id": 21, "position": {"x": 0.18, "y": -0.08}}
]
""")

# Object sizes (same as C++ map)
# Object ID → (width, height) in meters (top-down footprint, inflated for orientation safety)
object_dimensions = {
    # Basic Object Set
    1:  (0.11, 0.11),  # F20_20_B: 20x20mm profile
    2:  (0.11, 0.11),  # F20_20_G: 20x20mm profile
    3:  (0.11, 0.11),  # S40_40_B: 40x40mm profile
    4:  (0.11, 0.11),  # S40_40_G: 40x40mm profile
    5:  (0.12, 0.12),  # M20_100 Screw
    6:  (0.05, 0.05),  # M20 nut
    7:  (0.06, 0.06),  # M30 nut

    # Advanced Object Set - Part 1
    20: (0.017, 0.017),  # Axis2
    21: (0.07, 0.07),    # Bearing2
    22: (0.06, 0.04),    # Housing
    23: (0.05, 0.04),    # Motor2
    24: (0.03, 0.03),    # Spacer

    # Advanced Object Set - Part 2
    25: (0.02, 0.02),    # Screwdriver
    26: (0.02, 0.02),    # Wrench
    27: (0.02, 0.02),    # Drill
    28: (0.015, 0.015),  # AllenKey
}


x_min = 0.1
x_max = x_min + 0.2
y_min, y_max = -0.3, 0.3
gripper_clearance = 0.0999

# Build bounding boxes
bounding_boxes = []
for obj in scanned_objects:
    id = obj["id"]
    x, y = obj["position"]["x"], obj["position"]["y"]
    w, h = object_dimensions.get(id, (0.02, 0.02))
    x0, y0 = x - w/2, y - h/2
    bounding_boxes.append((x0, y0, w, h))

# Try to find a placement
# Try to find a placement
found = False
for xi in range(int(x_min*100), int(x_max*100), 1):
    for yi in range(int(y_min*100), int(y_max*100), 1):
        x = xi / 100
        y = yi / 100

        # Check if gripper stays within bounds
        if (x - gripper_clearance < x_min or x + gripper_clearance > x_max or
            y - gripper_clearance < y_min or y + gripper_clearance > y_max):
            continue

        overlaps = False
        for (x0, y0, w, h) in bounding_boxes:
            if (x >= x0 - gripper_clearance and x <= x0 + w + gripper_clearance and
                y >= y0 - gripper_clearance and y <= y0 + h + gripper_clearance):
                overlaps = True
                break
        if not overlaps:
            place_x, place_y = x, y
            found = True
            print(f"Placement found at: x = {place_x:.3f} m, y = {place_y:.3f} m (center of gripper)")
            break
    if found:
        break

if not found:
    print("No valid placement found.")


# Plot
fig, ax = plt.subplots()
ax.set_xlim(y_max, y_min)  # Flip the axis
ax.set_ylim(x_min, x_max)      # X axis is now vertical (forward)

ax.set_xlabel("Y (left-right)")
ax.set_ylabel("X (forward)")
ax.set_title("FindPlacingPose Visualization")
ax.set_aspect('equal')

# Draw existing objects
for (x0, y0, w, h) in bounding_boxes:
    # Swap X and Y for plotting
    ax.add_patch(patches.Rectangle(
        (y0, x0), h, w, edgecolor='red', facecolor='pink'
    ))

# Draw placement
if found:
    ax.plot(place_y, place_x, 'bo', markersize=8, label='Placement Spot')  # swapped
    ax.add_patch(patches.Circle((place_y, place_x), gripper_clearance, color='blue', alpha=0.2))
else:
    print("No valid placement found.")

plt.legend()
plt.grid(True)
plt.show()
