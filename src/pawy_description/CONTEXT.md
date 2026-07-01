# pawy_description

This package contains the URDF/xacro description files for Pawy, a bipedal wheeled robot.

---

## Language

**Pawy**:
A bipedal wheeled robot with two legs, each having a hip, knee, and wheel joint.
_Avoid_: sweeper (different robot)

**Lever**:
The structural link of a leg between two joints. The hip lever connects the body to the knee joint; the knee lever connects the knee joint to the wheel. Both are 20 cm long.
_Avoid_: link, segment, arm (when referring to the hip/knee structural members specifically)

**Rest Pose**:
The zero-position posture of the robot: hip levers tilted 30° forward from vertical, knee levers tilted 30° backward from vertical, forming a zigzag "ready to push forward" stance.
_Avoid_: home position, default pose

## Sensors

**IMU**:
An inertial measurement unit mounted at the center of the body, publishing angular velocity and linear acceleration at 200 Hz.
_Avoid_: accelerometer, gyro (it combines both)

**Lidar**:
A 2D lidar mounted on top of the body, publishing 360° planar scan ranges at 10 Hz.
_Avoid_: laser scanner, range finder

**Force-Torque Sensor**:
A virtual sensor (no physical link) that measures the wrench at a leg joint, publishing at 100 Hz.
_Avoid_: load cell, strain gauge