# Boids in Ros2
- Michael Jenz
- Winter 2025

https://github.com/user-attachments/assets/91a0a227-35fd-4751-b333-62c2ec5786ab

## Overview
This package is a simple implementation of boids in ros2 using rviz.

Simple rules for inter boid behavior create suprizingly lifelike behavior in these 'bird droids'. The rules are as follows: 

1. matching - going the same direction
2. centering - being pulled towards the center of a flock 
3. avoidance - moving away from boids that are too close

There are also rules pertaining to the boundaries of the arena, as well as parameters relating to how far boids can see, and how close other boids are allowed to be called visible range and protected range respectively.

## Use
1. Clone the repository in a blank ros workspace.
2. Build and source
3. Run the command `ros2 launch boidsim sim.launch.xml`
4. To tune parameters run `rqt` and use the dynamic reconfigure tool to adjust the paramters using sliding bars