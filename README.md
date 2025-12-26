# IMU_KalmanFilter_Implementation — Attitude Estimation from IMU

## Project Overview

This project demonstrates **attitude estimation** (orientation in 3D space) using an Inertial Measurement Unit (IMU) consisting of a **gyroscope** and **accelerometer**. The implementation compares three approaches to highlight the importance of measurement data in filtering and state estimation.

The work here is inspired by the tutorial video: https://www.youtube.com/watch?v=DbE4PMgqp3s
The tutor demonstrates the same project in MATLAB in the video; this repository contains only the C++ implementation.

### The Problem

An IMU gyroscope measures angular velocities but suffers from **integration drift** — small errors accumulate over time, causing the estimated orientation to diverge significantly from the true value. An accelerometer can provide static orientation references, but is noisy and only works when the device is not accelerating. A **Kalman filter** optimally combines these measurements to produce accurate attitude estimates.

### The Goal

Estimate the 3D orientation (roll φ, pitch θ, yaw ψ) of a moving object by:
1. **Predicting** orientation change from gyroscope angular velocities
2. **Correcting** predictions using accelerometer measurements
3. **Balancing** prediction confidence vs. measurement noise

---

## Implementation: Three Scenarios

This project implements **three different approaches** to demonstrate the importance of measurement data:

### 1. **Pure Gyro Integration (EulerIntegrate.cpp)**
   - **What it does:** Integrates angular velocities from the gyroscope without any correction
   - **Equation:** $q_{k+1} = q_k + 0.5 \cdot dt \cdot \Omega_k \cdot q_k$
   - **Pros:** Simple, fast, no assumptions about motion
   - **Cons:** **Accumulates drift** over time — error grows unbounded
   - **Use case:** Very short duration measurements only
   - **Result:** Visible drift accumulates over time

### 2. **Kalman Filter: Gyro Only (KalmanFilter.cpp with ignoreAccelerometer=1)**
   - **What it does:** Uses a Kalman filter with only prediction step (no measurement updates)
   - **Process:**
     - **Prediction:** Estimate new orientation from gyroscope
     - **No Update:** Skip accelerometer measurements
   - **Behavior:** Very similar to pure integration but with uncertainty tracking
   - **Purpose:** Demonstrates that **measurement updates are essential** for drift correction
   - **Result:** Will drift similarly to scenario 1 if allowed to run long

### 3. **Kalman Filter: Gyro + Accelerometer (KalmanFilter.cpp with accelerometer enabled)**
   - **What it does:** Combines gyroscope predictions with accelerometer corrections
   - **Process:**
     - **Prediction Step:** Update state using gyroscope angular velocities
     - **Measurement Update:** Correct using accelerometer as a reference
   - **Pros:** 
     - **Eliminates drift** — accelerometer provides absolute reference
     - **Optimal estimation** — Kalman gain balances gyro reliability vs accelerometer noise
     - **Bounded errors** — estimates remain accurate over long periods
   - **Cons:** Requires accelerometer to be in known state (horizontal at initialization)
   - **Result:** Most accurate, drift-free attitude estimation
   - **Best for:** Long-duration or continuous orientation tracking

**Key Insight:** Without accelerometer measurements, the Kalman filter provides no additional benefit over pure integration. The measurement update is **essential** for rejecting drift.

---

## The Kalman Filter Architecture

### Why Quaternions (not just Euler angles)

- **No gimbal lock:** Euler angles suffer singularities (e.g., pitch near ±90°); quaternions remain well-defined for all orientations.
- **Stable integration:** Quaternion kinematics are linear in the angular-rate matrix, enabling smooth numeric integration with fewer singularities and better drift behavior.
- **Compact, normalized state:** Only one unit-norm constraint; rotation matrices require 6 constraints, Euler angles have trigonometric coupling.
- **Interpolation and composition:** Quaternions compose and interpolate (slerp) smoothly; Euler angles introduce order-dependent, non-commutative coupling that magnifies integration error.
- **Filter friendliness:** Kalman prediction with `A = I + 0.5·dt·Ω` is straightforward; Euler-angle rate equations contain tan/asin singularities and blow up near gimbal positions.

### State Representation: Quaternions

We represent orientation as a **unit quaternion** $q = [q_0, q_1, q_2, q_3]$ (also written as $[w, x, y, z]$):
- **Advantage:** Avoids gimbal lock that plagues Euler angles
- **Unit constraint:** $||q|| = 1$ is maintained through normalization

### Prediction Step (Using Gyroscope)

The state transition matrix for quaternion dynamics:

$$A = I + 0.5 \cdot dt \cdot \Omega$$

where $\Omega$ is the skew-symmetric matrix from angular velocities:

$$\Omega = \begin{bmatrix}
0 & -\omega_x & -\omega_y & -\omega_z \\
\omega_x & 0 & \omega_z & -\omega_y \\
\omega_y & -\omega_z & 0 & \omega_x \\
\omega_z & \omega_y & -\omega_x & 0
\end{bmatrix}$$

**Prediction equation:**
$$\hat{x}_{k|k-1} = A \hat{x}_{k-1|k-1}$$

**Covariance prediction:**
$$P_{k|k-1} = A P_{k-1|k-1} A^T + Q$$

where $Q$ is process noise covariance (gyro noise model). Here: $Q = 0.0001 \cdot I$

### Update Step (Using Accelerometer)

The accelerometer provides a measurement of the quaternion via Euler angles:

$$\phi_{acc} = \arcsin\left(\frac{-a_y}{g\cos(\theta)}\right)$$

$$\theta_{acc} = \arcsin\left(\frac{a_x}{g}\right)$$

where $g = 9.81$ m/s² and $a_x, a_y$ are accelerometer readings.

**Kalman gain** (how much to trust the measurement):
$$K = P_{k|k-1} H^T (H P_{k|k-1} H^T + R)^{-1}$$

where $H = I$ (identity, measuring all quaternion components) and $R$ is measurement noise covariance (accelerometer noise model). Here: $R = 10 \cdot I$

**State update:**
$$\hat{x}_{k|k} = \hat{x}_{k|k-1} + K(z_k - H\hat{x}_{k|k-1})$$

**Covariance update (Joseph form for numerical stability):**
$$P_{k|k} = (I - K H) P_{k|k-1} (I - K H)^T + K R K^T$$

### Why Measurement Updates Matter

Without measurement updates:
- Gyroscope errors accumulate → **drift grows over time**
- Even small gyro bias leads to large attitude error if uncorrected

With accelerometer corrections:
- Absolute pitch and roll are corrected continuously
- Accelerometer provides "gravity vector" reference → no accumulated drift
- Small-signal variations (noise) are filtered out by Kalman gain
- **Errors remain bounded** regardless of duration

---

## Quaternion to Euler Angle Conversion

After filtering, convert quaternion $q = [q_0, q_1, q_2, q_3]$ to Euler angles:

$$\psi = \arctan2(2(q_1 q_2 + q_0 q_3), q_0^2 + q_1^2 - q_2^2 - q_3^2) \quad \text{(Yaw)}$$

$$\theta = \arcsin\left(\max\left(-1, \min\left(1, -2(q_1 q_3 - q_0 q_2)\right)\right)\right) \quad \text{(Pitch)}$$

$$\phi = \arctan2(2(q_2 q_3 + q_0 q_1), q_0^2 - q_1^2 - q_2^2 + q_3^2) \quad \text{(Roll)}$$

The clamping ensures numerical stability when small errors push the asin argument outside $[-1, 1]$.

---

## Features

- **Quaternion-based representation** — avoids gimbal lock
- **State-space prediction** — accurate gyroscope integration
- **Adaptive measurement updates** — optional accelerometer fusion
- **Three test scenarios** — understand the role of measurement data
- **Quaternion normalization** — maintains unit constraint for stability
- **Visualization** — plot and compare all scenarios

---

## Dependencies

- **C++20** or later
- **Eigen3** — Linear algebra library
- **libmatio** — MATLAB file I/O library
- **Python 3** (for visualization)
  - matplotlib
  - numpy
  - pandas

### Install Dependencies (Ubuntu/Debian)

```bash
sudo apt update
sudo apt install libeigen3-dev libmatio-dev cmake python3 python3-pip pkg-config
pip3 install matplotlib numpy pandas
```

### Install Dependencies (macOS with Homebrew)

```bash
brew install eigen matio cmake python3
pip3 install matplotlib numpy pandas
```

---

## Building

### Using CMake (Recommended)

```bash
mkdir build
cd build
cmake ..
make
```

The compiled binaries will be in `build/bin/`.

### Manual Compilation

```bash
# Build KalmanFilter
g++ -std=c++20 -I/usr/include/eigen3 KalmanFilter.cpp -o KalmanFilter \
    $(pkg-config --cflags matio) $(pkg-config --libs matio)

# Build EulerIntegrate
g++ -std=c++20 EulerIntegrate.cpp -o EulerIntegrate \
   $(pkg-config --cflags matio) $(pkg-config --libs matio)
```

---

## Usage & Testing

### Scenario 1: Pure Integration Baseline

```bash
./EulerIntegrate
```

**Output:** `euler_angles.csv`

Run this to establish the baseline. This demonstrates pure gyro integration without any drift correction.

---

### Scenario 2 & 3: Kalman Filter

```bash
./KalmanFilter
```

**Interactive prompts:**

1. **Ignore accelerometer? (1 = yes, 0 = no)**
   - **1** → Scenario 2: Gyro-only Kalman filter (prediction only, no measurement updates)
   - **0** → Scenario 3: Full Kalman filter with accelerometer fusion

2. **Normalize quaternion after prediction? (1 = yes, 0 = no)**
   - **0** → Results match pure integration (Scenario 1) exactly
   - **1** → Slightly different but more numerically stable

**Recommended workflow:**

1. Run EulerIntegrate
2. Run KalmanFilter with `ignoreAccelerometer=1, normalization=0` (should match step 1)
3. Run KalmanFilter with `ignoreAccelerometer=0, normalization=0` (see improvement from accelerometer)

**Output:**
- `euler_angles_kf.csv` (when ignoring accelerometer)
- `euler_angles_kf_accel.csv` (when using accelerometer)

---

## Expected Results Comparison

### Qualitative comparison (device/run dependent):

| Scenario | Behavior | Characteristics |
|----------|----------|-----------------|
| **Scenario 1:** Pure Integration | Gyro-only integration | Baseline — accumulates drift over time |
| **Scenario 2:** Kalman (No Accel) | Prediction only (no updates) | Nearly identical to Scenario 1 — covariance grows but state is uncorrected |
| **Scenario 3:** Kalman + Accel | Prediction + measurement | Drift-free in pitch/roll via gravity reference; yaw follows gyro with process model |

**Critical Insight:** Scenarios 1 and 2 produce nearly identical results. This demonstrates that **the measurement update is absolutely essential** for the Kalman filter to provide any benefit. Without it, tracking uncertainty grows but the state estimates don't improve.

### Plots and Data (Saved Results)

All scenarios have been run; CSVs and PNGs are in the project root:

- Scenario 1 (Pure Integration): `euler_angles.csv`, `euler_angles.png`
- Scenario 2 (Kalman, no accel): `euler_angles_kf.csv`, `euler_angles_kf.png`
- Scenario 3 (Kalman + accel): `euler_angles_kf_accel.csv`, `euler_angles_kf_accel.png`

Use these PNGs directly in reports or presentations; each shows psi/yaw, theta/pitch, and phi/roll versus iteration.

#### Embedded Plots

Scenario 1 — Pure Integration
![Pure Integration](euler_angles.png)

Scenario 2 — Kalman, no accelerometer (prediction only)
![Kalman No Accel](euler_angles_kf.png)

Scenario 3 — Kalman with accelerometer fusion
![Kalman + Accel](euler_angles_kf_accel.png)

**Image explanations:**
- **Pure Integration:** Gyro-only integration shows noticeable drift over time (yaw/pitch/roll follow the uncorrected trajectory).
- **Kalman No Accel:** Nearly identical to pure integration because measurement updates are skipped; covariance grows but the state is not corrected.
- **Kalman + Accel:** Drift is removed; pitch and roll stay bounded due to gravity reference, yaw remains stable given the gyro data and process model.

---

## Visualization

After running test scenarios, visualize the results:

```bash
python3 plot_euler_angles.py
```

This creates plots comparing estimated Euler angles over time. You should see:
- **Scenario 1 & 2:** Similar trajectories (both drift without correction)
- **Scenario 3:** Pitch constrained by gravity reference (no drift)

---

## Practical Applications

- **Drone/Quadcopter Attitude Control** — Real-time orientation for stabilization
- **VR/AR Headset Tracking** — Head orientation estimation with minimal latency
- **Robot Navigation** — IMU-based localization and self-righting
- **Smartphone Sensors** — Screen rotation, step detection, fall detection
- **Inertial Navigation** — High-accuracy short-term orientation tracking
- **Marine Navigation** — Ship/boat attitude for stabilization systems

---

## Key Takeaways

1. **Gyroscopes drift** — Integration of angular velocities accumulates errors
2. **Accelerometers provide references** — They measure gravity (static offset) but are noisy
3. **Kalman filter needs both** — Prediction from gyros + correction from accelerometers
4. **Measurement updates are critical** — Without them, estimation has no advantage
5. **Optimal fusion** — Kalman gain automatically weights predictions vs measurements based on noise covariances

---

## Further Reading

- **Kalman Filter Theory:** Welch, G., & Bishop, G. (2006). *An Introduction to the Kalman Filter*
- **Quaternion Mathematics:** https://www.euclideanspace.com/maths/geometry/rotations/conversions/
- **IMU Sensor Fusion:** https://github.com/xioTechnologies/Fusion
- **MATLAB matio:** https://github.com/tbeu/matio

---

## License

This project is provided as-is for educational and research purposes.
