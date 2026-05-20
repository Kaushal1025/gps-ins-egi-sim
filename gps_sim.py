"""
gps_sim.py
Simulates a GPS receiver providing position fixes at regular intervals.
GPS dropouts are modeled to simulate signal loss scenarios common in
embedded navigation environments (e.g., under terrain, jamming, etc.)
"""

import numpy as np


class GPSSimulator:
    """
    Simulates a GPS receiver with configurable update rate and dropout periods.

    Attributes:
        update_rate_hz (float): How often GPS provides a fix (default 1 Hz)
        noise_std_m (float): Position noise standard deviation in meters
        dropout_intervals (list): List of (start, end) time tuples for GPS dropouts
    """

    def __init__(self, update_rate_hz=1.0, noise_std_m=2.5, dropout_intervals=None):
        self.update_rate_hz = update_rate_hz
        self.noise_std = noise_std_m
        self.dropout_intervals = dropout_intervals or []

    def is_available(self, t):
        """Returns True if GPS signal is available at time t."""
        for start, end in self.dropout_intervals:
            if start <= t <= end:
                return False
        return True

    def get_fix(self, true_x, true_y, t):
        """
        Returns a noisy GPS fix at time t, or None if GPS is unavailable.

        Args:
            true_x (float): True X position in meters
            true_y (float): True Y position in meters
            t (float): Current simulation time in seconds

        Returns:
            tuple or None: (x, y) GPS fix with noise, or None if unavailable
        """
        if not self.is_available(t):
            return None

        noisy_x = true_x + np.random.normal(0, self.noise_std)
        noisy_y = true_y + np.random.normal(0, self.noise_std)
        return (noisy_x, noisy_y)