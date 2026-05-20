# Embedded GPS/INS (EGI) Navigation Simulation

A software simulation of an Embedded GPS/INS (EGI) navigation system built in Python, modeling the sensor fusion techniques used in real avionics navigation subsystems.

## Overview

Modern aircraft navigation systems combine GPS position fixes with Inertial Navigation System (INS) dead reckoning to maintain continuous position awareness — even when GPS signals are unavailable (terrain masking, jamming, or signal dropout). This project simulates that core behavior.

**Key concepts modeled:**
- GPS receiver with configurable noise and dropout intervals
- INS dead reckoning using simulated accelerometer and gyroscope data
- Complementary filter sensor fusion (GPS + INS)
- Drift accumulation during GPS dropout and correction on re-acquisition
- Position error analysis and visualization

## Project Structure

```
gps_ins_sim/
├── gps_sim.py        # GPS receiver simulator with dropout modeling
├── ins_sim.py        # INS dead reckoning using accelerometer/gyroscope data
├── fusion.py         # EGI sensor fusion (complementary filter)
├── main.py           # Simulation runner and visualization
├── requirements.txt  # Dependencies
└── README.md
```

## How It Works

### 1. GPS Simulator (`gps_sim.py`)
Simulates a GPS receiver providing position fixes at 1 Hz with configurable Gaussian noise (default ±2.5m). Supports dropout intervals to simulate signal loss.

### 2. INS Simulator (`ins_sim.py`)
Models an IMU (accelerometer + gyroscope) and performs dead reckoning:
- Integrates angular rate → heading
- Integrates acceleration → velocity
- Integrates velocity → position

Sensor noise causes drift to accumulate over time — the fundamental challenge of pure INS navigation.

### 3. EGI Fusion (`fusion.py`)
Implements a complementary filter:
- **GPS available:** Correct INS drift using weighted GPS fix
- **GPS unavailable:** Pure INS dead reckoning (drift accumulates)
- **GPS restored:** Resume corrections, drift reduces

### 4. Simulation Scenario
- Vehicle follows a circular path (radius=100m, speed=10m/s)
- GPS dropout from **t=30s to t=60s** simulates signal loss
- EGI maintains position estimate through dropout using INS only
- Outputs trajectory plot and position error over time

## Setup & Run

**Requirements:** Python 3.8+

```bash
# Clone the repo
git clone https://github.com/Kaushal1025/gps-ins-egi-sim
cd gps-ins-egi-sim

# Install dependencies
pip install -r requirements.txt

# Run the simulation
python main.py
```

## Output

The simulation prints key metrics and generates a two-panel plot:

| Metric | Description |
|--------|-------------|
| Average position error | Mean deviation from true path over full run |
| Max position error | Worst-case drift (occurs near end of GPS dropout) |
| GPS fixes received | Number of valid GPS updates during simulation |

**Left panel:** Vehicle trajectory showing true path, EGI estimate, GPS fixes, and dropout zone  
**Right panel:** Position error over time with GPS dropout region highlighted

## Why This Matters

In real avionics systems like those used in military simulators (e.g., CAE DNI systems), EGI subsystems are responsible for maintaining accurate navigation state during GPS-denied operations. The core challenge — sensor drift during GPS outages and drift correction on re-acquisition — is exactly what this simulation models.

## Technologies

- **Python** — simulation logic and data processing
- **NumPy** — sensor noise modeling, signal integration, mathematical analysis
- **Matplotlib** — trajectory and error visualization
- **Git** — version control

## Author

Kaushal Pagadala  
University of Central Florida — B.S. Computer Science  
kpagadala0707@gmail.com