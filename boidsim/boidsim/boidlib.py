"""
Class defenition for boids tracking 
position, velocity, and updating state.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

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
        self.vx_ = (np.random.rand(num_boids) - 0.5) * .5
        self.vy_ = (np.random.rand(num_boids) - 0.5) * .5



        # initialize protected and visual range
        self.protected_range = .25
        self.visible_range = 1

        # initialize margins for turning
        self.margin = 1
        self.top_margin = self.margin
        self.bottom_margin = self.arena_len - self.margin
        self.left_margin = self.margin
        self.right_margin = self.arena_len - self.margin

        # initialize speed limit
        self.max_speed = 3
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
            distance = np.sqrt(close_dx**2 + close_dy**2)

            # check for neighbors in protected range
            mask = (distance > 0) & (distance < self.protected_range)

            self.vx_[boid_id] += np.sum(close_dx[mask]) * self.avoidance_factor
            self.vy_[boid_id] += np.sum(close_dy[mask]) * self.avoidance_factor

    def alignment(self):
        """Apply alignment rule for all boids and update velocities."""
        # for each boid
        for boid_id in range(self.num_boids):
            # calculate distance between this boid and others
            close_dx = self.x_[boid_id] - self.x_
            close_dy = self.y_[boid_id] - self.y_
            distance = np.sqrt(close_dx**2 + close_dy**2)

            # calculate number of neighboring boids within visible range
            mask = (distance > 0) & (distance < self.visible_range)
            
            # if there are neighboring boids
            if np.any(mask) > 0:
                # calculate average velocity of neighboring boids
                xvel_avg = np.mean(self.vx_[mask])
                yvel_avg = np.mean(self.vy_[mask])
                
                # update velocities
                self.vx_[boid_id] += (xvel_avg - self.vx_[boid_id]) * self.matching_factor
                self.vy_[boid_id] += (yvel_avg - self.vy_[boid_id]) * self.matching_factor

    def cohesion(self):
        """Apply cohesion rule for all boids and update velocities."""
        # for each boid
        for boid_id in range(self.num_boids):
            # calculate distance between this boid and others
            close_dx = self.x_[boid_id] - self.x_
            close_dy = self.y_[boid_id] - self.y_
            distance = np.sqrt(close_dx**2 + close_dy**2)

            # calculate number of neighboring boids within visible range
            mask = (distance > 0) & (distance < self.visible_range)
            
            # if there are neighboring boids
            if np.any(mask) > 0:
                # calculate average position of neighboring boids
                xpos_avg = np.mean(self.x_[mask])
                ypos_avg = np.mean(self.y_[mask])

                # update the velocity
                self.vx_[boid_id] += (xpos_avg - self.x_[boid_id]) * self.centering_factor
                self.vy_[boid_id] += (ypos_avg - self.y_[boid_id]) * self.centering_factor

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

    def speed_limit(self):
        """Enforce limits on the boid speeds."""
        # calculate speed
        speed = np.sqrt(self.vx_**2 + self.vy_**2)
        mask = speed > 0

        # update vel
        self.vx_[mask & (speed > self.max_speed)] *= self.max_speed / speed[mask & (speed > self.max_speed)]
        self.vy_[mask & (speed > self.max_speed)] *= self.max_speed / speed[mask & (speed > self.max_speed)]

        self.vx_[mask & (speed < self.min_speed)] *= self.min_speed / speed[mask & (speed < self.min_speed)]
        self.vy_[mask & (speed < self.min_speed)] *= self.min_speed / speed[mask & (speed < self.min_speed)]

    def update_position(self):
        """Update boid position."""
        self.x_ += self.vx_
        self.y_ += self.vy_

    def step(self):
        self.separation()
        self.alignment()
        self.cohesion()
        self.edges()
        self.speed_limit()
        self.update_position()


# ---- Visualization ----

def run_simulation():
    boids = Boids(num_boids=30)

    fig, ax = plt.subplots()
    scatter = ax.scatter(boids.x_, boids.y_)

    ax.set_xlim(0, boids.arena_len)
    ax.set_ylim(0, boids.arena_len)
    ax.set_title("Boids Simulation")

    def animate(frame):
        boids.step()
        scatter.set_offsets(np.c_[boids.x_, boids.y_])
        return scatter,

    anim = FuncAnimation(fig, animate, frames=200, interval=50)
    plt.show()


if __name__ == "__main__":
    run_simulation()