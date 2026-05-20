"""
ins_sim.py
Inertial Navigation System (INS) simulator using dead reckoning.
Models an accelerometer and gyroscope to estimate position and heading
when GPS is unavailable. Drift accumulates over time without correction,
which is the core limitation INS systems face in real embedded navigation.
"""

import numpy as np


class INSSimulator:
    """
    Simulates an Inertial Measurement Unit (IMU) and dead reckoning navigation.

    Dead reckoning estimates current position by integrating velocity over time,
    starting from a known position. Sensor noise causes drift to accumulate.

    Attributes:
        accel_noise_std (float): Accelerometer noise in m/s^2
        gyro_noise_std (float): Gyroscope noise in rad/s
        dt (float): Time step in seconds
    """

    def __init__(self, init_x=0.0, init_y=0.0, init_heading=0.0,
                 accel_noise_std=0.05, gyro_noise_std=0.01, dt=0.1):
        # State
        self.x = init_x
        self.y = init_y
        self.heading = init_heading  # radians
        self.vx = 0.0
        self.vy = 0.0

        # Noise parameters
        self.accel_noise_std = accel_noise_std
        self.gyro_noise_std = gyro_noise_std
        self.dt = dt

    def step(self, true_accel_x, true_accel_y, true_angular_rate):
        """
        Advances INS state by one time step using noisy sensor readings.

        Args:
            true_accel_x (float): True acceleration in X direction (m/s^2)
            true_accel_y (float): True acceleration in Y direction (m/s^2)
            true_angular_rate (float): True angular rate (rad/s)

        Returns:
            tuple: Estimated (x, y) position after this step
        """
        # Add sensor noise to simulate real IMU behavior
        noisy_accel_x = true_accel_x + np.random.normal(0, self.accel_noise_std)
        noisy_accel_y = true_accel_y + np.random.normal(0, self.accel_noise_std)
        noisy_angular_rate = true_angular_rate + np.random.normal(0, self.gyro_noise_std)

        # Integrate angular rate to update heading
        self.heading += noisy_angular_rate * self.dt

        # Integrate acceleration to update velocity
        self.vx += noisy_accel_x * self.dt
        self.vy += noisy_accel_y * self.dt

        # Integrate velocity to update position
        self.x += self.vx * self.dt
        self.y += self.vy * self.dt

        return (self.x, self.y)

    def correct(self, gps_x, gps_y, alpha=0.8):
        """
        Applies a weighted GPS correction to reduce accumulated INS drift.
        Uses a simple complementary filter: blends GPS fix with INS estimate.

        Args:
            gps_x (float): GPS X position fix
            gps_y (float): GPS Y position fix
            alpha (float): Weight for INS estimate (0=full GPS, 1=full INS)
        """
        self.x = alpha * self.x + (1 - alpha) * gps_x
        self.y = alpha * self.y + (1 - alpha) * gps_y