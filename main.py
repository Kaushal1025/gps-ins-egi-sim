"""
main.py
Main simulation runner for the Embedded GPS/INS (EGI) Navigation System.

Simulates a vehicle following a circular path with:
- GPS dropouts between t=30s and t=60s (simulating signal loss)
- INS dead reckoning maintaining position estimate during dropout
- Sensor fusion correcting INS drift when GPS resumes
- Visualization of true path, GPS fixes, and EGI estimated path
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

from gps_sim import GPSSimulator
from ins_sim import INSSimulator
from fusion import EGIFusion


def generate_true_trajectory(duration=100, dt=0.1):
    """
    Generates ground truth trajectory: circular path with radius 100m.

    Returns:
        List of (t, x, y, accel_x, accel_y, angular_rate) tuples
    """
    trajectory = []
    radius = 100.0       # meters
    speed = 10.0         # m/s
    angular_vel = speed / radius  # rad/s

    for i, t in enumerate(np.arange(0, duration, dt)):
        angle = angular_vel * t
        x = radius * np.cos(angle)
        y = radius * np.sin(angle)

        # Centripetal acceleration
        accel_x = -angular_vel ** 2 * x
        accel_y = -angular_vel ** 2 * y

        trajectory.append((t, x, y, accel_x, accel_y, angular_vel))

    return trajectory


def run_simulation():
    print("=" * 55)
    print("  Embedded GPS/INS (EGI) Navigation Simulation")
    print("=" * 55)
    print(f"  Trajectory : Circular path, radius=100m, speed=10m/s")
    print(f"  GPS dropout: t=30s to t=60s")
    print(f"  Duration   : 100 seconds")
    print("=" * 55)

    # Configure GPS with a dropout window from t=30 to t=60
    gps = GPSSimulator(
        update_rate_hz=1.0,
        noise_std_m=2.5,
        dropout_intervals=[(30.0, 60.0)]
    )

    # Configure INS starting at the trajectory's initial position
    ins = INSSimulator(
        init_x=100.0, init_y=0.0,
        accel_noise_std=0.05,
        gyro_noise_std=0.01,
        dt=0.1
    )

    # Initialize fusion system
    egi = EGIFusion(ins=ins, gps=gps)

    # Generate ground truth trajectory
    trajectory = generate_true_trajectory(duration=100, dt=0.1)

    # Run simulation
    results = []
    for t, x, y, ax, ay, ang_rate in trajectory:
        state = egi.update(x, y, ax, ay, ang_rate, t)
        results.append(state)

    # Extract data for plotting
    times     = [r['time']      for r in results]
    est_xs    = [r['est_x']     for r in results]
    est_ys    = [r['est_y']     for r in results]
    true_xs   = [r['true_x']    for r in results]
    true_ys   = [r['true_y']    for r in results]
    gps_avail = [r['gps_available'] for r in results]

    gps_times = [r['time']          for r in results if r['gps_fix']]
    gps_xs    = [r['gps_fix'][0]    for r in results if r['gps_fix']]
    gps_ys    = [r['gps_fix'][1]    for r in results if r['gps_fix']]

    # Compute position error
    errors = [np.sqrt((e - t_)**2 + (ey - ty)**2)
              for e, t_, ey, ty in zip(est_xs, true_xs, est_ys, true_ys)]

    max_err = max(errors)
    avg_err = np.mean(errors)

    print(f"\n  Results:")
    print(f"  Average position error : {avg_err:.2f} m")
    print(f"  Max position error     : {max_err:.2f} m")
    print(f"  GPS dropout duration   : 30s")
    print(f"  GPS fixes received     : {len(gps_xs)}")

    # --- Plot ---
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    fig.suptitle('Embedded GPS/INS (EGI) Navigation Simulation', fontsize=14, fontweight='bold')

    # Plot 1: Trajectory
    ax1 = axes[0]
    ax1.plot(true_xs, true_ys, 'k-', linewidth=1.5, label='True Path', zorder=1)
    ax1.plot(est_xs, est_ys, 'b--', linewidth=1.5, label='EGI Estimate', zorder=2)
    ax1.scatter(gps_xs, gps_ys, c='green', s=10, label='GPS Fixes', zorder=3, alpha=0.6)

    # Highlight dropout segment
    dropout_true_xs = [r['true_x'] for r in results if not r['gps_available']]
    dropout_true_ys = [r['true_y'] for r in results if not r['gps_available']]
    ax1.plot(dropout_true_xs, dropout_true_ys, 'r-', linewidth=2.5,
             label='GPS Dropout Zone', zorder=2)

    ax1.set_title('Vehicle Trajectory')
    ax1.set_xlabel('X Position (m)')
    ax1.set_ylabel('Y Position (m)')
    ax1.legend(loc='upper right', fontsize=8)
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.3)

    # Plot 2: Position error over time
    ax2 = axes[1]
    ax2.plot(times, errors, 'b-', linewidth=1.2, label='Position Error')
    ax2.axvspan(30, 60, alpha=0.15, color='red', label='GPS Dropout (t=30s\u2013t=60s)')
    ax2.axhline(avg_err, color='orange', linestyle='--', linewidth=1,
                label=f'Avg Error: {avg_err:.2f}m')
    ax2.set_title('EGI Position Error Over Time')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Position Error (m)')
    ax2.legend(fontsize=8)
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('egi_simulation_results.png', dpi=150, bbox_inches='tight')
    print(f"\n  Plot saved: egi_simulation_results.png")
    plt.show()


if __name__ == '__main__':
    run_simulation()