#!/usr/bin/env python

import rospy
import random
from geometry_msgs.msg import Point

def random_pose_publisher():
    rospy.init_node('random_pose_publisher', anonymous=True)
    pub = rospy.Publisher('/random_pose', Point, queue_size=10)
    rate = rospy.Rate(200) # Increased to 200 Hz for even smoother motion

    # Initial pose of the dynamic_sphere (from world file, not directly used for range, but good reference)
    # initial_x, initial_y, initial_z = -2.465838067966992, 11.982671854132107, 0.8904902653815281

    # Define the new 2-meter cubic bounding box as requested:
    # X range: [-1.0, 1.0]
    # Y range: [-1.0, 1.0]
    # Z range: [0.5, 2.5]
    x_min, x_max = 1.0, 3.0
    y_min, y_max = -1.0, 1.0
    z_min, z_max = 0.5, 2.0 # Adjusted Z to be above ground and within ~2m range

    # Start current position at the center of the new bounding box, or initial_pose if it's within range
    # For simplicity, let's start at the center of the new desired range.
    current_x, current_y, current_z = (x_min + x_max) / 2.0, (y_min + y_max) / 2.0, (z_min + z_max) / 2.0
    target_x, target_y, target_z = current_x, current_y, current_z # Start at current position
    speed = 0.6 # meters per second (you can adjust this for faster/slower movement)
    step_size = speed / 200.0 # Corrected: distance moved per update (speed / frequency)

    while not rospy.is_shutdown():
        # Calculate distance to current target
        distance_to_target = ((target_x - current_x)**2 + \
                              (target_y - current_y)**2 + \
                              (target_z - current_z)**2)**0.5

        # If current position is very close to the target, generate a new one
        if distance_to_target < 0.01: # Threshold for generating a new target (e.g., 1 cm)
            # Snap current position to old target to ensure new segment starts exactly from old target
            current_x, current_y, current_z = target_x, target_y, target_z

            target_x = random.uniform(x_min, x_max)
            target_y = random.uniform(y_min, y_max)
            target_z = random.uniform(z_min, z_max)
            rospy.loginfo("New target: x=%.2f, y=%.2f, z=%.2f", target_x, target_y, target_z)
            
            # Recalculate distance to the new target from the snapped current position
            distance_to_target = ((target_x - current_x)**2 + \
                                  (target_y - current_y)**2 + \
                                  (target_z - current_z)**2)**0.5

        # Move towards the target
        if distance_to_target > 0:
            # Calculate normalized direction vector
            direction_x = (target_x - current_x) / distance_to_target
            direction_y = (target_y - current_y) / distance_to_target
            direction_z = (target_z - current_z) / distance_to_target

            # Determine the actual distance to move this step, capped by distance_to_target
            move_distance = min(step_size, distance_to_target)

            # Update current position
            current_x += direction_x * move_distance
            current_y += direction_y * move_distance
            current_z += direction_z * move_distance
        else: # If distance_to_target is 0 (already at target), make sure current is target
            current_x, current_y, current_z = target_x, target_y, target_z

        random_point = Point()
        random_point.x = current_x
        random_point.y = current_y
        random_point.z = current_z

        pub.publish(random_point)
        rate.sleep()

if __name__ == '__main__':
    try:
        random_pose_publisher()
    except rospy.ROSInterruptException:
        pass 