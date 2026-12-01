# Failure_ontology
The failure interpretation ontology covering several sources of failures in automated planning and also during the execution phases is introduced with the purpose of working the planning more informed and the execution prepared for recovery. The proposed failure interpretation ontological module covers: 1) geometric failures, that may appear when e.g. the robot can not reach to grasp/place an object, there is no free-collision path or there is no feasible Inverse Kinematic (IK) solution. 2) hardware related failures that may appear when e.g. the robot in a real environment requires to be re-calibrated (gripper or arm), or it is sent to a non-reachable configuration. 3) software agent related failures, that may appear when e.g. the robot has software components that fail like when an algorithm is not able to extract the proper features.

## MuJoCo example

`mujoco_example/` contains a small runnable example: a Universal Robots UR5e with a Robotiq 2F-85 gripper in MuJoCo attempts six box picks, five of which fail in different ways (no IK solution, collision with a fixed object, collision with a movable object, a slippery object the gripper cannot hold, grasp pose misses the object). Each failure is detected from simulation data and looked up in `failure_ontology/owl/failure_geom.owl`, and the matching classes, their superclasses and their cause/treatment restrictions are printed.

```
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py
```

See [mujoco_example/README.md](mujoco_example/README.md) for details and limits.
