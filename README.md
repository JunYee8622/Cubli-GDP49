# Cubli GDP 49 — Reaction-Wheel Balancing Cube

A self-balancing cube built by **GDP 49**, a team of five MEng Mechanical Engineering students at the
University of Southampton (FEEG6013 Group Design Project, 2026/27). The cube balances on an edge, and
eventually on a corner, by spinning reaction wheels inside it. Its design follows ETH Zürich's
[Cubli](https://idsc.ethz.ch/research-dandrea/research-projects/archive/cubli.html) and Willem Pennings'
open-source [balancing-cube](https://github.com/willem-pennings/balancing-cube).

**This repository holds the team's electronics, control and software work:** firmware, state estimation,
controller design and tuning, sensor test kits, simulation and data analysis. Mechanical CAD and
manufacturing files are kept separately.

> Project started: **October 2026**
> Supervisor: Dr Lucas Queiroz Machado
>
> Team: Jun Yee See, Cameron Reader, Brian Chan, Oscar Roucka-Brown, Luke Ingles

---

## Demo

**Phase 1: edge balancing on one reaction wheel**

<!-- To add the video: edit this README on github.com, drag the .mp4 onto this line, and GitHub will
     replace it with a https://github.com/user-attachments/assets/... link that plays inline. -->
VIDEO_LINK_HERE

---

## The problem

The cube is an inverted pendulum: left alone, it falls. Each face carries a motor driving a flywheel.
When a wheel accelerates, the cube gets an equal and opposite reaction torque, and the controller uses
that torque to hold the cube upright. To do this, the system has to:

1. **Estimate** its own state (tilt, tilt rate, wheel speed) from a noisy IMU and the motor Hall sensors
2. **Decide** what motor torque to apply, many hundreds of times a second
3. **Act** through a motor driver that runs its own current loop, staying inside current, voltage and speed limits

All three must work on a small microcontroller, in real time, on real hardware.

---

## Roadmap

### Phase 1 — 1D: edge balancing, one motor ✅ *(Oct – Nov 2026)*
The cube rests on one edge and balances in a single plane, using one reaction wheel.

- [x] IMU bring-up, calibration and characterisation (6-test kit, Python + MATLAB)
- [x] Motor and driver bring-up: maxon ESCON in current mode, PI speed loop on the ESP32
- [x] WiFi telemetry (UDP) and over-the-air firmware updates
- [x] Parameter identification: wheel inertia and motor torque constant
- [x] Edge balancing on hardware (based on Willem Pennings' controller, re-tuned for our cube)
- [x] Battery-powered balancing

### Phase 2 — 1D: our own controllers and estimators *(next)*
Use the working edge-balancing rig as a testbed.

- [ ] Our own discrete LQR on the cube, compared against the current baseline
- [ ] Constrained MPC (respects current and wheel-speed limits explicitly) vs LQR
- [ ] Online estimation of balance point / centre of mass (EKF or RLS)
- [ ] Measure the recovery envelope: the largest disturbance the cube can recover from, compared with theory
- [ ] Model-to-data correlation: calibrate the simulation against logged hardware runs

### Phase 3 — 3D: corner balancing, three motors
The cube balances on a single corner, so all three reaction wheels have to work together.

- [ ] Team motherboard PCB (Rev A, adapted from Willem Pennings' design) assembled and validated
- [ ] Three-motor build with full 3D attitude estimation (quaternions)
- [ ] 3D attitude controller and tuning
- [ ] Disturbance rejection while balanced on a corner

### Phase 4 — Jump-up *(stretch goal)*
The cube jumps up from lying flat: face → edge → corner.

- [ ] Servo-actuated positive-stop brake on each reaction wheel
- [ ] Face-to-edge jump, then edge-to-corner jump
- [ ] Check whether one IMU is enough during the impact

---

## Results so far (Phase 1)

| Area | Result |
|---|---|
| Edge balancing | Longest continuous balance **256 s**. Steady runs held tilt to **0.35° std** (95% within ±0.66°) |
| Control loop | 250 Hz on ESP32-S3 |
| Accelerometer calibration | Gravity magnitude error **2.7% → 0.06%** (six-pose calibration) |
| Gyro | Bias of ~1°/s removed. Drift **< 0.3°/min** after calibration. Scale factor 1.0000 ± 0.0024 |
| Static angle accuracy | 0.05–0.2° at cube-face angles |
| Vibration robustness | Filtered angle changed by only 0.02–0.03° std at up to 1000 rpm wheel speed |
| Wheel inertia (measured) | 5.93 × 10⁻⁴ kg·m², from a current-pulse test |
| Motor torque constant | 0.036 Nm/A |

---

## Hardware

| Component | Part |
|---|---|
| Microcontroller | ESP32-S3 (DevKitC for Phase 1) |
| IMU | TDK ICM-20948 (Adafruit breakout for Phase 1) |
| Motor | maxon EC 45 flat 60 W, open rotor (591477) |
| Motor driver | maxon ESCON Module 24/2, current (torque) mode |
| Feedback | IMU + motor Hall sensors + ESCON analogue speed output |
| Structure | 150 mm cube |
| PCB | Team motherboard Rev A in KiCad, adapted from Willem Pennings' design, with an added main fuse on the battery board |

---

## Repository structure

```
├── IMU/                         IMU test kit: firmware + Python and MATLAB analysis
│   ├── python/                  six calibration/characterisation tests, serial logger
│   └── MATLAB/                  MATLAB port of the tests, LQR design (lqr_edge.m), motor analysis
├── WillemCodeUpdated/           Edge-balancing firmware adapted from Willem Pennings' cube-controller
│   ├── cube-controller/         ESP32 firmware, log_udp.py telemetry logger, analyze_pid.m tuning tool
│   │   └── logs/                logged balance runs (CSV)
│   └── accelerometer-calibration/
├── BodyDyn.py, MotorDynamics.py,   Python simulation: body + motor dynamics, thermal checks,
│   ThermalChecks.py, ParameterSweep.py   controller gain optimisation
├── cubeRepGUI.py                Pygame visualiser of the simulated cube
├── fake_data/                   synthetic IMU logs for dry-running the test scripts
└── data/                        raw IMU recordings
```

---

## Control approach

**Model.** In Phase 1 the cube is a planar reaction-wheel inverted pendulum with three states:
tilt θ, tilt rate θ̇ and wheel speed ω. The input is motor current, which is proportional to torque.
The upright position is unstable. Wheel speed must also be kept within limits, otherwise the wheel
saturates and can no longer produce torque.

**Estimation.** The gyro and accelerometer are fused into a tilt estimate; we compared complementary
and Kalman filters on real data. Wheel speed comes from a Hall-sensor observer.

**Control.** The current balancing controller uses full-state feedback on the quaternion attitude error
plus wheel terms. Its gains were tuned with a model-based MATLAB tool (`analyze_pid.m`), which:
- identifies the plant from logged data
- simulates the closed loop with torque and wheel-speed saturation
- searches for gains, using an LQR design as reference

The tuned gains were then refined on hardware. Phase 2 replaces this baseline with our own LQR and MPC.

**Actuation.** Control is cascaded. The ESCON closes the inner current loop. The ESP32 runs the
outer balance loop, plus safety logic: arm/cut-off angles, an overspeed trip, and a torque-response
watchdog.

---

## Getting started

1. **Firmware:** open `WillemCodeUpdated/cube-controller/cube-controller.ino` in the Arduino IDE
   (ESP32 Arduino core 2.0.x). Set the cube's parameters in `src/definitions/parameters.h`.
2. **Telemetry:** connect the ESP32 and the laptop to the same 2.4 GHz hotspot, then run
   `python log_udp.py`. Logs are saved to `logs/`.
3. **Tuning:** run `analyze_pid('logs/<file>.csv')` in MATLAB to plot a run and get suggested gains.
4. **IMU tests:** see [`IMU/README.md`](IMU/README.md).

> ⚠️ Safety: reaction wheels store a lot of energy. Keep the ESCON power within reach, test with a hand
> near the cube, and use a battery rather than a bench supply when braking hard (regenerated energy can
> trip the driver on overvoltage).

---

## Team

GDP 49, University of Southampton: Jun Yee See, Cameron Reader, Brian Chan, Oscar Roucka-Brown, Luke Ingles.
Work is split across mechanical design, electronics, simulation, and state estimation & control.

## Acknowledgements

- **Willem Pennings** — [balancing-cube](https://github.com/willem-pennings/balancing-cube). Our motherboard
  and Phase 1 firmware are adapted from his open-source design.
- **ETH Zürich, Institute for Dynamic Systems and Control** — the original Cubli
  (Gajamohan, Merz, Thommen & D'Andrea, 2012; Muehlebach & D'Andrea, 2017).

## Licence

Our own code is under the MIT Licence (see `LICENSE`). Code and hardware adapted from Willem Pennings'
balancing-cube keep their original licence. See the upstream repository.
