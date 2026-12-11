# autonomy-sim

**A C++ simulator for GPS-denied navigation.** A simulated vehicle patrols a map
using only its noisy sensors to know where it is. Partway through each lap it
drives into a GPS jamming zone. A Kalman filter that also estimates the IMU's bias
keeps it localized until GPS returns, and its uncertainty ellipse grows to cover
the true position the whole time.

![demo](docs/demo.gif)

*Blue: true position. Yellow: the filter's estimate, with its 3σ uncertainty
ellipse. Red box: GPS jamming zone.*

---

## The problem

An autonomous vehicle never knows its true position. It only has sensors, and
every sensor is wrong in its own way:

| Sensor | What it measures | How it's wrong |
|---|---|---|
| GPS | position | noisy (±5 px per reading), but doesn't drift, and can be jammed |
| IMU | velocity | smooth, but has a **bias** that slowly wanders, so errors build up over time |

GPS alone is jittery. IMU alone drifts. And when GPS is jammed, the vehicle has
to rely on its IMU alone, which is a core problem for military drones and aircraft.

## Approach

**A 6-state linear Kalman filter** (C++, Eigen) tracks:

```
[ x, y, vx, vy, bias_x, bias_y ]
```

Each frame:
1. **Predict:** move the estimate forward with a constant-velocity model. Uncertainty grows.
2. **GPS update** (skipped inside the jamming zone): correct position.
3. **IMU update:** the IMU is modeled as reading *velocity + bias*, so the
   filter can tell real motion apart from sensor error.

While GPS is available, the filter **learns the IMU's bias**: GPS shows how fast
the vehicle is really moving, and the steady disagreement with the IMU is the
bias. Inside the jamming zone it subtracts that learned bias before dead
reckoning (estimating position from velocity alone).

The **3σ uncertainty ellipse** is drawn from the position part of the covariance
matrix P: an eigendecomposition gives its axis lengths and rotation. If the filter
is honest, the true position stays inside it.

The vehicle plans routes with **A\*** on an occupancy grid (obstacles inflated by
the vehicle's radius) and steers using the **filter's estimate**, never the true
position.

## Results

These are informal results from individual ~40–60 s runs. A Monte Carlo evaluation
is in progress (see roadmap).

| | Without bias estimation | With bias estimation |
|---|---|---|
| Worst error per pass through the jamming zone | 20 → 56 px, **growing every lap** | 11–24 px, **stable every lap** |
| True position inside the 3σ ellipse while jammed | ❌ escaped every lap | ✅ every sample (worst: 60% of the radius) |

- With GPS available, the average position error is **~2.4 px**, compared with ~6.7 px for raw GPS.
- In one run, the IMU was **43 px/s** off by the 4th lap. Dead reckoning on that
  IMU would be off by about 130 px after 3 s without GPS. The filter stayed within 13 px.

**How I got here:** the first version (a 4-state filter without bias) was
*overconfident*. In the jamming zone, the true position slipped outside its 3σ
ellipse. Tuning the noise parameters couldn't fix it, because the IMU's error is
a slowly wandering bias, not random noise that averages out. Adding the bias to
the filter's state fixed it.

## Build and run

Requires CMake ≥ 3.20, a C++20 compiler, [SFML 3](https://www.sfml-dev.org/) and
[Eigen 3](https://eigen.tuxfamily.org/).

```bash
# macOS (Homebrew)
brew install cmake sfml eigen

git clone https://github.com/aaenperez/autonomy-sim.git
cd autonomy-sim
cmake -S . -B build
cmake --build build
cd build && ./autonomy_sim   # run from build/ (assets are loaded from ../assets)
```

Each run writes `build/kalman_log.csv` (truth, GPS, estimate, IMU, error, 3σ, and
GPS status at 10 Hz) for analysis.

## Code structure

| File | Role |
|---|---|
| `src/main.cpp` | Simulation loop: sense → estimate → plan → steer → draw → log |
| `src/KalmanFilter2D.*` | 6-state Kalman filter; generic `update(z, H, R)` serves every sensor |
| `src/GPS.*`, `src/IMU.*` | Sensor models (Gaussian noise; random-walk bias), polymorphic `Sensor` base |
| `src/Pathfinder.*` | A* on a 60×40 grid, 8-connected, obstacle inflation |
| `src/Agent.*`, `src/Obstacle.*` | Vehicle motion and AABB collision |
| `src/Lidar.*` | 360-ray lidar (used for landmark navigation in a later phase) |

## Roadmap

- [x] Matrix Kalman filter, covariance ellipse, GPS jamming zone, IMU bias estimation
- [ ] **Evaluation:** fixed timestep, seeded runs, Monte Carlo, RMSE, and NEES consistency tests
- [ ] **Realistic vehicle:** heading, an IMU measuring acceleration and turn rate, EKF
- [ ] **Landmark navigation:** lidar range/bearing to landmarks, EKF update, data
      association under clutter, and IMU-only vs. GPS+IMU vs. landmark EKF compared side by side

## License

MIT. The bundled font (`assets/SourceCodePro-Regular.ttf`) is Source Code Pro by
Adobe, licensed under the SIL Open Font License 1.1 (see `assets/SourceCodePro-LICENSE.md`).
