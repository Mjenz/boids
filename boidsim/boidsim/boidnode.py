import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor

from visualization_msgs.msg import Marker, MarkerArray

from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped

from tf_transformations import quaternion_from_euler, quaternion_about_axis

import numpy as np


class Boids():
    """Group of simulated birds called Boids."""

    def __init__(self, num_boids):
        """Initialize instance of boid class."""
        self.num_boids = num_boids

        # initialize arena size
        self.arena_len = 10

        # positions + velocities
        self.x_ = np.random.rand(num_boids) * self.arena_len
        self.y_ = np.random.rand(num_boids) * self.arena_len
        self.z_ = np.random.rand(num_boids) * self.arena_len
        self.vx_ = (np.random.rand(num_boids) - 0.5) * .1
        self.vy_ = (np.random.rand(num_boids) - 0.5) * .1
        self.vz_ = (np.random.rand(num_boids) - 0.5) * .1

        # initialize protected and visual range
        self.protected_range = .25
        self.visible_range = 1

        # initialize margins for turning
        self.margin = 1
        self.top_margin = self.margin
        self.bottom_margin = self.arena_len - self.margin
        self.left_margin = self.margin
        self.right_margin = self.arena_len - self.margin
        self.low_margin = self.margin
        self.high_margin = self.arena_len - self.margin

        # initialize speed limit
        self.max_speed = 1
        self.min_speed = 0

        # initialize separation, matching, cohesion, turning, parameters
        self.avoidance_factor = 0.5
        self.matching_factor = 0.05
        self.centering_factor = 0.05
        self.turn_factor = 0.1
    
    def separation(self):
        """Apply separation rule for all boids and update velocities."""
        # for all boids
        for boid_id in range(self.num_boids):
            # sum the difference in position from given boid
            close_dx = self.x_[boid_id] - self.x_
            close_dy = self.y_[boid_id] - self.y_
            close_dz = self.z_[boid_id] - self.z_
            distance = np.sqrt(close_dx**2 + close_dy**2 + close_dz**2)

            # check for neighbors in protected range
            mask = (distance > 0) & (distance < self.protected_range)

            self.vx_[boid_id] += np.sum(close_dx[mask]) * self.avoidance_factor
            self.vy_[boid_id] += np.sum(close_dy[mask]) * self.avoidance_factor
            self.vz_[boid_id] += np.sum(close_dz[mask]) * self.avoidance_factor

    def alignment(self):
        """Apply alignment rule for all boids and update velocities."""
        # for each boid
        for boid_id in range(self.num_boids):
            # calculate distance between this boid and others
            close_dx = self.x_[boid_id] - self.x_
            close_dy = self.y_[boid_id] - self.y_
            close_dz = self.y_[boid_id] - self.z_
            distance = np.sqrt(close_dx**2 + close_dy**2 + close_dz**2)

            # calculate number of neighboring boids within visible range
            mask = (distance > 0) & (distance < self.visible_range)
            
            # if there are neighboring boids
            if np.any(mask) > 0:
                # calculate average velocity of neighboring boids
                xvel_avg = np.mean(self.vx_[mask])
                yvel_avg = np.mean(self.vy_[mask])
                zvel_avg = np.mean(self.vz_[mask])
                
                # update velocities
                self.vx_[boid_id] += (xvel_avg - self.vx_[boid_id]) * self.matching_factor
                self.vy_[boid_id] += (yvel_avg - self.vy_[boid_id]) * self.matching_factor
                self.vz_[boid_id] += (zvel_avg - self.vz_[boid_id]) * self.matching_factor

    def cohesion(self):
        """Apply cohesion rule for all boids and update velocities."""
        # for each boid
        for boid_id in range(self.num_boids):
            # calculate distance between this boid and others
            close_dx = self.x_[boid_id] - self.x_
            close_dy = self.y_[boid_id] - self.y_
            close_dz = self.z_[boid_id] - self.z_
            distance = np.sqrt(close_dx**2 + close_dy**2 + close_dz**2)

            # calculate number of neighboring boids within visible range
            mask = (distance > 0) & (distance < self.visible_range)
            
            # if there are neighboring boids
            if np.any(mask) > 0:
                # calculate average position of neighboring boids
                xpos_avg = np.mean(self.x_[mask])
                ypos_avg = np.mean(self.y_[mask])
                zpos_avg = np.mean(self.z_[mask])

                # update the velocity
                self.vx_[boid_id] += (xpos_avg - self.x_[boid_id]) * self.centering_factor
                self.vy_[boid_id] += (ypos_avg - self.y_[boid_id]) * self.centering_factor
                self.vz_[boid_id] += (zpos_avg - self.z_[boid_id]) * self.centering_factor

    def edges(self):
        """Update boids to turn away from edges."""
        # for each boid
        for boid_id in range(self.num_boids):
            # check rules, update velocities
            if self.x_[boid_id] < self.left_margin:
                self.vx_[boid_id] += self.turn_factor
            if self.x_[boid_id] > self.right_margin:
                self.vx_[boid_id] -= self.turn_factor
            if self.y_[boid_id] > self.bottom_margin:
                self.vy_[boid_id] -= self.turn_factor
            if self.y_[boid_id] < self.top_margin:
                self.vy_[boid_id] += self.turn_factor
            if self.z_[boid_id] > self.low_margin:
                self.vz_[boid_id] -= self.turn_factor
            if self.z_[boid_id] < self.high_margin:
                self.vz_[boid_id] += self.turn_factor

    def speed_limit(self):
        """Enforce limits on the boid speeds."""
        # calculate speed
        speed = np.sqrt(self.vx_**2 + self.vy_**2 + self.vz_**2)
        mask = speed > 0

        # update vel
        self.vx_[mask & (speed > self.max_speed)] *= self.max_speed / speed[mask & (speed > self.max_speed)]
        self.vy_[mask & (speed > self.max_speed)] *= self.max_speed / speed[mask & (speed > self.max_speed)]
        self.vz_[mask & (speed > self.max_speed)] *= self.max_speed / speed[mask & (speed > self.max_speed)]

        self.vx_[mask & (speed < self.min_speed)] *= self.min_speed / speed[mask & (speed < self.min_speed)]
        self.vy_[mask & (speed < self.min_speed)] *= self.min_speed / speed[mask & (speed < self.min_speed)]
        self.vz_[mask & (speed < self.min_speed)] *= self.min_speed / speed[mask & (speed < self.min_speed)]

    def update_position(self):
        """Update boid position."""
        self.x_ += self.vx_
        self.y_ += self.vy_
        self.z_ += self.vz_

    def step(self):
        self.separation()
        self.alignment()
        self.cohesion()
        self.edges()
        self.speed_limit()
        self.update_position()


class Simulation(Node):
    """Simulate boids in rviz."""

    def __init__(self):
        super().__init__('simulation')

        # declare and get boid count, only set during launch
        self.declare_parameter('boid_count', 40)
        self.count = self.get_parameter('boid_count').value

        # create instance of Boids class
        self.boid = Boids(self.count)

        # create range
        general_range= FloatingPointRange(from_value=0.0, to_value=5.0, step=0.001)

        
        # declare and get parameters
        self.declare_parameter('protected_range', 0.25, ParameterDescriptor(
            description='protected_range',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('visible_range', 1.0,ParameterDescriptor(
            description='visible_range',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('margin', 1.0,ParameterDescriptor(
            description='margin',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('max_speed', 1.0,ParameterDescriptor(
            description='max_speed',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('min_speed', 0.0,ParameterDescriptor(
            description='min_speed',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('avoidance_factor', 0.5,ParameterDescriptor(
            description='avoidance_factor',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('matching_factor', 0.05,ParameterDescriptor(
            description='matching_factor',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('centering_factor', 0.05,ParameterDescriptor(
            description='centering_factor',
            floating_point_range=[general_range]
            ))
        self.declare_parameter('turn_factor', 0.1,ParameterDescriptor(
            description='turn_factor',
            floating_point_range=[general_range]
            ))

        self.boid.protected_range = self.get_parameter('protected_range').value
        self.boid.visible_range = self.get_parameter('visible_range').value
        self.boid.margin = self.get_parameter('margin').value
        self.boid.max_speed = self.get_parameter('max_speed').value
        self.boid.min_speed = self.get_parameter('min_speed').value
        self.boid.avoidance_factor = self.get_parameter('avoidance_factor').value
        self.boid.matching_factor = self.get_parameter('matching_factor').value
        self.boid.centering_factor = self.get_parameter('centering_factor').value
        self.boid.turn_factor = self.get_parameter('turn_factor').value

        # create broadcaster
        self.static_broadcaster = StaticTransformBroadcaster(self)

        # create publisher for marker array
        qos = QoSProfile(depth=10, 
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.mrkr_pub = self.create_publisher(
            MarkerArray, '/visualization_marker_array', qos)    
        
        # create timer to update paramters
        self.param_timer = self.create_timer(1.0, self.param_timer_callback)
        
        # create timer to run simulation step
        self.sim_timer = self.create_timer(1/30.0, self.sim_timer_callback)

        # publish transform
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'world'
        t.transform.translation.x = self.boid.arena_len/2
        t.transform.translation.y = self.boid.arena_len/2
        t.transform.translation.z = 0.0
        t.transform.rotation.w = 1.0

        # publish transform
        self.static_broadcaster.sendTransform(t)
        
    def param_timer_callback(self):
        self.boid.protected_range = self.get_parameter('protected_range').value
        self.boid.visible_range = self.get_parameter('visible_range').value
        self.boid.margin = self.get_parameter('margin').value
        self.boid.max_speed = self.get_parameter('max_speed').value
        self.boid.min_speed = self.get_parameter('min_speed').value
        self.boid.avoidance_factor = self.get_parameter('avoidance_factor').value
        self.boid.matching_factor = self.get_parameter('matching_factor').value
        self.boid.centering_factor = self.get_parameter('centering_factor').value
        self.boid.turn_factor = self.get_parameter('turn_factor').value

    def sim_timer_callback(self):
        # advance simulation one step
        self.boid.step()

        # initialize empty arrays
        marker_array = MarkerArray()
        temp_array = []

        # get time
        t = self.get_clock().now().to_msg()

        for ii in range(self.boid.num_boids):

            forward = np.array([0,-1,0])
            v = [self.boid.vx_[ii], self.boid.vy_[ii], self.boid.vz_[ii]]
            v = v / np.linalg.norm(v)

            axis = np.cross(forward, v)
            angle = np.arccos(np.clip(np.dot(forward, v), -1.0, 1.0))

            if np.linalg.norm(axis) < 1e-6:
                qx, qy, qz, qw = 0, 0, 0, 1
            else:
                axis = axis / np.linalg.norm(axis)
                qx, qy, qz, qw = quaternion_about_axis(angle, axis)

            # initialize marker
            marker = Marker()

            marker.header.frame_id = 'map'
            marker.header.stamp = t

            marker.ns = 'boid'
            marker.id = ii

            marker.type = Marker.MESH_RESOURCE
            marker.mesh_resource = "package://boidsim/meshes/Crow_Final.STL"
            marker.action = Marker.ADD

            marker.pose.position.x = self.boid.x_[ii]
            marker.pose.position.y = self.boid.y_[ii]
            marker.pose.position.z = self.boid.z_[ii]

            marker.pose.orientation.x = qx
            marker.pose.orientation.y = qy
            marker.pose.orientation.z = qz
            marker.pose.orientation.w = qw

            marker.scale.x = 0.0008
            marker.scale.y = 0.0008
            marker.scale.z = 0.0008

            marker.color.r = 1.0
            marker.color.g = 1.0
            marker.color.b = 1.0
            marker.color.a = 1.0
            
            marker_array.markers.append(marker)

        self.mrkr_pub.publish(marker_array)


def main(args=None):
    """Run the arena node."""
    try:
        with rclpy.init(args=args):
            sim = Simulation()
            rclpy.spin(sim)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
