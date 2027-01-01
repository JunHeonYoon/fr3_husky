# Identified joint dynamics

This directory contains only approved runtime dynamics, one file per physical
arm:

- `left_fr3_dynamics.yaml`
- `right_fr3_dynamics.yaml`

Each file is a ROS parameter file. The launch files give the files of the
selected arms to the node that applies them to MuJoCo and to the controller,
which adds them to its robot model. Absence of a file means that the
corresponding arm keeps its MJCF defaults and its URDF model.
Candidates, convergence state, dataset identifiers, hashes, and validation
metrics belong under `sim2real_project/outputs`, not in these runtime files.

Each approved file contains exactly the seven joints of its arm under
`joint_dynamics`, by joint name. Every joint has four non-negative values:

```yaml
/**:
  ros__parameters:
    joint_dynamics:
      left_fr3_joint1:
        armature: 0.0
        damping: 0.0
        frictionloss: 0.0
        delay: 0.0
```

The offline identification workflow produces an approved runtime file only
after its convergence and validation gates pass. Copy that file here as
`<side>_fr3_dynamics.yaml`, then rebuild `fr3_husky_description` before launch
so the installed package contains the approved parameters.
