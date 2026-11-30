# Model Parameters and Licenses

The A3 Ultra model omits both wrist camera assemblies, including their mounts and inertial contributions (0.337 kg total). Both ankle pitch origins have zero local y offset. Each robot uses 65 collision shapes, and the models share 20 distinct collision meshes.

## Motor parameters and joint assignments

The table gives bench-fitted parameters at the gearbox output shaft for both robots. Constant-speed runs in both directions were used to estimate viscous damping and Coulomb friction. Dynamic tests at 1, 3 and 5 Hz were used to estimate the additional rotational inertia.

| Motor | `armature` (kg·m²) | `damping` (N·m·s/rad) | `frictionloss` (N·m) | Driven axes |
|---|---:|---:|---:|---|
| PFP41 | 0.00065 | 0.0046 | 0.067 | Wrist pitch and yaw, head pitch and yaw |
| PFP59 | 0.0043 | 0.032 | 0.36 | Shoulder yaw, elbow, wrist roll |
| PFP78 | 0.0085 | 0.031 | 0.48 | Shoulder pitch and roll, four ankle cranks (upper and lower), two waist cranks (left and right) |
| PFP93 | 0.060 | 0.035 | 1.3 | Hip pitch, roll and yaw, waist yaw |
| PFP110 | 0.11 | 0.077 | 1.4 | Knee |

The analysis covered 14 recordings. Repeated tests were grouped by serial number, then individual units were weighted equally. PFP78, PFP93 and PFP110 each had one sample of confirmed model identity. The passive ankle and waist pitch and roll axes use zero for all three parameters.

Both models set the PFP59 actuator torque limit to the motor's specified peak of ±36 N·m. The source URDF specifies a joint effort limit of 24 N·m.

## Head drives and pitch return spring

Head pitch and yaw on both T3.0 robots use the PFP-41-48 and the PFP41 parameters above. The pitch return spring is neutral at mechanical zero. For a deflection α in degrees, its restoring torque is τ = −0.068α N·m. A +10° deflection produces −0.68 N·m. The MJCF uses the equivalent stiffness of 3.896113 N·m/rad with zero preload. The spring acts even when the motor receives no command.

## Ankle and waist closed chains

| Mechanism | Rod length between ball centers | Motor shaft location at zero pose | HAL motor order and axes |
|---|---|---|---|
| Each ankle | Long 273.000 mm, short 195.000 mm | 270.5 and 192.5 mm above the ankle universal joint | Upper, lower. Both axes point along −X |
| Waist | 97.000 mm on each side | (0, ±59, 75) mm from the waist pitch origin | Left, right. Both axes point along +X |

The cranks and rods use estimated component inertias. At the assembled zero pose, their mass, first moment and inertia are subtracted from the corresponding shank or waist body before the parts are modeled separately. The serial output joints and passive rod ball joints use zero damping and friction. The standing keyframe solves the closed chains for the specified serial joint angles. [Standing targets in radians](../tools/pd_stand_angles.json)

## Motion control scope

The transmission converts motor position, velocity and torque to serial joint coordinates. MIT commands use 16 bits for position and 12 bits each for velocity, torque and gains, with saturation at the configured bounds. The simulator generates the arm and leg feedback sequence numbers. Thermal protection, emergency stop and lift-off protection are hardware system functions.

## Model maintenance

The checked-in MJCFs, meshes and YAML files are ready to build. To regenerate the models, supply the robot description directory, collision asset directory and closed-chain reference MJCF to the generator. It applies the coordinate corrections, maps joints and checks meshes.

```bash
.venv/bin/python tools/generate_models.py --help
.venv/bin/python tools/update_hal_profiles.py --help
.venv/bin/python tests/models.py
```

## Licenses

The repository code uses the [Mulan Permissive Software License, Version 2](../LICENSE). The project team prepared the collision meshes used by both models.

SONIC distributes the weights used in closed-loop validation under its [model license](https://github.com/AgibotTech/sonic_for_a3/blob/main/checkpoints/089_step136000/LICENSE).
