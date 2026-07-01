# Generate MuJoCo MJCF from the flat URDF

The xacro description remains the source of truth, but the training environment builds a MuJoCo MJCF from the flat URDF instead of using the flat URDF directly. Direct MuJoCo loading of the flat URDF compiled Pawy as a fixed-base model with no actuators, which cannot train balance or apply the frozen Action contract. The build step therefore adds a floating base joint, compiles the augmented URDF through MuJoCo, then writes a native MJCF with a ground plane and six MuJoCo actuators in the Action vector order.
