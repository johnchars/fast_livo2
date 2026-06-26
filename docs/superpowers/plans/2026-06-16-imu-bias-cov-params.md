# IMU Bias Covariance Parameters Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `imu.b_acc_cov` and `imu.b_gyr_cov` in the ROS yaml actually control the IMU bias process noise used by `ImuProcess`.

**Architecture:** Keep the existing filter behavior and file structure unchanged, and only fix the missing parameter plumbing. Read the two bias covariance parameters in `LIVMapper::readParameters()`, store them as members, pass them into `ImuProcess` during `initializeComponents()`, and surface the loaded values in the startup log so runtime configuration is inspectable.

**Tech Stack:** ROS2 Humble, C++, `rclcpp`, existing FAST-LIVO2 parameter loading and IMU propagation code.

---

## File Responsibilities

- `include/LIVMapper.h` — stores runtime configuration fields used by `LIVMapper` during startup.
- `src/LIVMapper.cpp` — declares/reads ROS parameters, logs loaded config, and wires values into `ImuProcess`.
- `config/mid360.yaml` — already contains the target parameters and serves as a real configuration example for manual verification.

### Task 1: Add missing bias covariance configuration fields

**Files:**
- Modify: `include/LIVMapper.h`
- Modify: `src/LIVMapper.cpp`

- [ ] **Step 1: Add `b_acc_cov` and `b_gyr_cov` members to `LIVMapper`**

Add the two new runtime fields alongside the existing IMU covariance members in `include/LIVMapper.h`:

```cpp
double gyr_cov = 0, acc_cov = 0, inv_expo_cov = 0;
double b_gyr_cov = 0, b_acc_cov = 0;
```

- [ ] **Step 2: Declare the two ROS parameters with backward-compatible defaults**

In `LIVMapper::readParameters()` inside `src/LIVMapper.cpp`, add declarations next to the existing IMU declarations:

```cpp
try_declare.template operator()<double>("imu.b_acc_cov", 0.0001);
try_declare.template operator()<double>("imu.b_gyr_cov", 0.0001);
```

Expected result: configs that omit these keys continue to behave exactly like today because the default matches the current hard-coded value.

- [ ] **Step 3: Read the two parameters into the new members**

In the IMU parameter load block in `src/LIVMapper.cpp`, add:

```cpp
this->node->get_parameter("imu.b_acc_cov", b_acc_cov);
this->node->get_parameter("imu.b_gyr_cov", b_gyr_cov);
```

- [ ] **Step 4: Include the loaded values in startup logging**

Extend `LIVMapper::logLoadedParameters()` so the `[imu]` section prints both bias covariance values:

```cpp
RCLCPP_INFO(logger, "    imu.b_acc_cov: %.12g", b_acc_cov);
RCLCPP_INFO(logger, "    imu.b_gyr_cov: %.12g", b_gyr_cov);
```

Expected result: runtime logs show whether yaml values were actually loaded.

### Task 2: Replace hard-coded bias covariance wiring

**Files:**
- Modify: `src/LIVMapper.cpp`

- [ ] **Step 1: Replace the hard-coded gyroscope bias covariance**

In `LIVMapper::initializeComponents()` in `src/LIVMapper.cpp`, replace:

```cpp
p_imu->set_gyr_bias_cov(V3D(0.0001, 0.0001, 0.0001));
```

with:

```cpp
p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
```

- [ ] **Step 2: Replace the hard-coded accelerometer bias covariance**

In the same function, replace:

```cpp
p_imu->set_acc_bias_cov(V3D(0.0001, 0.0001, 0.0001));
```

with:

```cpp
p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
```

- [ ] **Step 3: Verify no other hard-coded startup path overrides these values**

Run:

```bash
rg -n "set_(gyr|acc)_bias_cov|b_acc_cov|b_gyr_cov|0\.0001" src/fast_livo2/src src/fast_livo2/include
```

Expected: the only startup wiring for bias covariance is through the new member-backed calls in `LIVMapper::initializeComponents()`.

### Task 3: Perform focused verification

**Files:**
- Modify: `src/LIVMapper.cpp`
- Modify: `include/LIVMapper.h`
- Verify against: `config/mid360.yaml`

- [ ] **Step 1: Build the package**

Run:

```bash
colcon build --packages-select fast_livo --symlink-install
```

Expected: build completes successfully with no compile errors from the new members or parameter reads.

- [ ] **Step 2: Confirm the package still accepts the existing config file**

Run the existing launch flow that uses `config/mid360.yaml` and inspect the startup log for the new `[imu]` lines:

```bash
source install/setup.bash && ros2 launch fast_livo real_mapping.launch.py
```

Expected log lines include:

```text
imu.b_acc_cov: 0.001
imu.b_gyr_cov: 0.001
```

using the values currently present in `config/mid360.yaml`.

- [ ] **Step 3: Confirm the values propagate into IMU initialization logging**

Inspect the later IMU initialization log emitted by `ImuProcess::Process2()` for the bias covariance values:

```text
IMU Initials: ba covarience: 0.00100000 0.00100000 0.00100000; bg covarience: 0.00100000 0.00100000 0.00100000
```

Expected: these values now match the yaml configuration rather than the previous hard-coded `0.0001`.

- [ ] **Step 4: Commit**

```bash
git add src/fast_livo2/include/LIVMapper.h src/fast_livo2/src/LIVMapper.cpp src/fast_livo2/docs/superpowers/plans/2026-06-16-imu-bias-cov-params.md
git commit -m "fix: wire IMU bias covariance parameters"
```

Expected: one focused commit containing only the parameter plumbing fix and its plan.
