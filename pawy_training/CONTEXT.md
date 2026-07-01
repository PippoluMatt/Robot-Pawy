# pawy_training

RL training pipeline for Pawy. Trains a balancing velocity controller in simulation (Gymnasium + MuJoCo) and exports it as an ONNX model for ROS 2 deployment.

---

## Language

**Velocity Command**:
A desired body velocity issued by Nav2 as a `TwistStamped` message. Components used: `linear.x` (forward), `angular.z` (yaw rate). `linear.y` is structurally zero — Pawy's wheels are non-holonomic and cannot strafe.
_Avoid_: cmd_vel, twist, velocity target (use "action" for what the policy outputs)

**Policy**:
The learned controller that converts a Velocity Command into joint actuator targets — position targets for hip and knee joints, velocity targets for wheel joints — while keeping the body balanced.
_Avoid_: controller, model, agent (use "ONNX model" for the exported artifact)

**Action**:
The six-dimensional output of the Policy: position targets for the four hip/knee joints and velocity targets for the two wheel joints. Outputs are in physical units and have a fixed deployment ordering documented in ADR-0004.
_Avoid_: motor command, control signal

**Observation**:
The policy's input at each timestep (33-dimensional): IMU data, Velocity Command, projected gravity, joint states, and the previous Action. Observations have a fixed deployment ordering documented in ADR-0003 and are normalized before feeding to the Policy.
_Avoid_: state, sensor reading

**ONNX Model**:
The exported artifact of training: a single ONNX graph that maps a float32 observation vector to a float32[6] Action. Includes embedded observation normalization so the ROS 2 deployment node feeds raw observations directly.
_Avoid_: policy (that's the learned controller; the ONNX model is its serialized form)

**Fall**:
An episode-ending failure condition triggered when any of the following occurs: body pitch or roll exceeds ±40°, base link height drops below 0.3m, or any link other than the wheel links makes contact with the ground.
_Avoid_: crash, failure, termination (use "Fall" for the physical event; use "termination" for the episode mechanic)

**Velocity Tracking Reward**:
A per-timestep reward computed as `exp(-((vx_actual - vx_cmd) / σ_vx)² - ((wz_actual - wz_cmd) / σ_wz)²)`, bounded between 0 and 1. Measures how closely the body velocity matches the Velocity Command while scaling forward-speed and yaw-rate error separately.
_Avoid_: tracking error (that's the quantity being penalized, not the reward)

**Balance Reward**:
A per-timestep reward computed as `1.0 + 0.5 * (cos(pitch) + cos(roll))`, combining a survival bonus with continuous posture terms that reward staying upright before a Fall occurs.
_Avoid_: stability reward, upright bonus (these are components, not the whole)

**Action Rate Penalty**:
A per-timestep penalty computed from the mean squared change between consecutive Actions after normalizing each Action dimension by its physical scale. Discourages jittery transitions without letting wheel velocity units dominate hip and knee position units.
_Avoid_: smoothness penalty, jitter penalty

**Episode**:
A single training run lasting at most 12 seconds, terminated early by a Fall or by the time cap.
_Avoid_: rollout, trajectory (those describe the data, not the training unit)

**Initial Conditions**:
The simulator state used to reset an Episode. Training Episodes start from a randomized state near Rest Pose with small bounded joint, base attitude, and velocity perturbations; evaluation and tests start from deterministic Rest Pose.
_Avoid_: start state, reset state

**Wheel-Derived Velocity**:
The body velocity computed from wheel joint angular velocities: forward speed as `wheel_radius × (left_wheel_vel + right_wheel_vel) / 2`, yaw rate as `wheel_radius × (right_wheel_vel - left_wheel_vel) / track_width`. Used in the Velocity Tracking Reward because it is measurable on the real robot.
_Avoid_: base velocity, ground truth velocity

**Curriculum**:
A staged training schedule that gradually increases task difficulty from balance-only, to straight-line velocity tracking, to gentle turning, to the full command range. Advancement between stages is triggered by a rolling mean Episode reward threshold plus a rolling Fall-rate cap.
_Avoid_: training schedule, learning progression

**Termination Penalty**:
A reward of -100 applied when a Fall occurs, discouraging the Policy from risking falls for marginal velocity tracking gains.
_Avoid_: fall penalty, crash penalty

**Domain Randomization**:
Training-time perturbation of simulation parameters to bridge the sim-to-real gap. Randomized parameters include: body mass (±15%), center of mass displacement (±2 cm), ground friction (0.5–1.2), max torque (85–100% of nominal), PD gains (kp ∈ [18, 22], kv ∈ [0.48, 0.52] around nominal kp=20, kv=0.5), IMU gyroscope noise (σ = 0.005 rad/s), encoder noise (σ = 0.001 rad), and actuator delay (0–2 simulation frames).
_Avoid_: sim randomization, perturbation

**Network**:
The policy and value function share a two-layer trunk of 256 units each with Tanh activation. The actor head outputs a diagonal Gaussian distribution (mean + learned std per action dimension). The critic head outputs a scalar value estimate.
_Avoid_: neural net, model architecture
