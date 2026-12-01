# Failure_ontology

An OWL ontology for interpreting failures in robot task planning and execution. It is meant for people who build planning and execution systems for robot manipulation and want a shared vocabulary for what failed, why, and which component reported it.

## Quick start

The repository includes a runnable example in MuJoCo. A Universal Robots UR5e with a Robotiq 2F-85 gripper attempts six box picks. One succeeds and five fail in different ways: no IK solution, collision with a fixed object, collision with a movable object, a slippery box the gripper cannot hold, and a grasp pose that misses the box. Each failure is detected from simulation data and looked up in the ontology.

From a fresh clone, with Python 3.11:

```
python3 -m venv .venv
.venv/bin/pip install -r mujoco_example/requirements.txt
.venv/bin/python mujoco_example/run.py
```

The script runs headless in about one second. For each scenario it prints the simulation evidence, the detected outcome, the matching ontology classes with their superclasses and cause/treatment restrictions, and a check against the expected class. The last line is a summary, and the exit status is non-zero if any scenario gives an unexpected class:

```
PASS: 6/6 scenarios gave the expected ontology class (0.7 s)
```

The first run downloads the robot models (MuJoCo Menagerie) through the `robot_descriptions` package, so it needs network access.

- Recording of one run: [mujoco_example/demo.mp4](mujoco_example/demo.mp4)
- Details, options (`--record`, `--view`) and limits: [mujoco_example/README.md](mujoco_example/README.md)

## Overview

The failure interpretation ontology covers several sources of failure in automated planning and during execution. Its purpose is to make planning better informed and execution prepared for recovery. The ontological module covers:

1. Geometric failures, which appear when, for example, the robot cannot reach an object to grasp or place it, there is no collision-free path, or there is no feasible inverse kinematics (IK) solution.
2. Hardware-related failures, which appear when, for example, a robot in a real environment needs to be recalibrated (gripper or arm), or it is sent to a non-reachable configuration.
3. Software-agent-related failures, which appear when, for example, a software component of the robot fails, such as an algorithm that is not able to extract the proper features.

### Main components

The ontology is in `failure_ontology/owl/failure_geom.owl` (IRI `http://www.ease-crc.org/ont/geom.owl`). It declares 68 classes, 11 object properties and 2 individuals, and imports `DUL.owl` and `ROS.owl`. The main classes are:

| Group | Classes | Role |
|---|---|---|
| Failure symptoms | `FailureSymptom` with `InceptionFailure` (equivalent to `PlanningPhase`), `PerformanceFailure` (equivalent to `ExecutionPhase`), `EndStateFailure`, `PhysicalFailure`, `CommunicationFailure` | Classification labels that interpret an event as a failure of some kind |
| Planning-related symptoms | `CapabilityFailure`, `ReachabilityFailure`, `IllPosedGoalFailure`, `MotionPlanningFailure`, `ResourceAvailabilityFailure`, `ObjectUnavailable` | Failures that prevent an action from being undertaken |
| Execution-related symptoms | `PlacementFailure`, `ResourceDepletionFailure`, `ObjectLost`, `Timeout`, `ConfigurationNotReached`, `ResourceNotAcquired`, `ObjectNotFound` | Failures during or at the end of an action |
| Hardware (body) failures | `BodyFailure`, `BodyPartFailure`, `ArmFailure`, `EndEffectorFailure`, `ActuatorFailure`, `SensorFailure`, `HeadFailure`, `TorsoFailure`, `LocomotorFailure`, `ElectricalFailure`, `BatteryFailure`, `MechanicalFailure` | Failures located in the body of the physical agent |
| Diagnoses | `FailureDiagnosis`, `GeometricFailureDiagnosis`, `NoIK`, `CollisionWithFixedObject`, `CollisionWithMovableObject`, `NoFeasiblePlacement`, `HardPlanningProblem` | Explanations of a symptom |
| Software agents | `SoftwareAgent`, `GeometricComponent`, `IK`, `CollisionChecker`, `MotionPlanner`, `GeometricFeasibilityChecker`, `PlacementRegionChecker`, `ObjectFeatureChecker`, `FailureSolver` | Components that answer queries, are named as causes, or are expected to treat a failure |
| Queries and results | `GeometricQuerying`, `IKQuerying`, `CollisionQuery`, `MotionPlanning`, `GeometricFeasibilityQuerying`, `PlacementRegionQuerying`, `QueryingResult`, `SuccessResult`, `FailureResult`, `QueryingStatus` | Requests to a component and their outcome (individuals `success` and `fail`) |
| Narrative | `TaskFailure`, `FailureNarrative`, `FailureNarrativeRole`, `AgentiveParticipant`, `EnactedPlan`, `PursuedGoal`, `FailureExplanation` | The context that ties an agent, plan, goal, symptom and explanation together |

The main object properties are `describesAsCause` and `describesAsTreatment` (from a diagnosis to the component that caused the failure or is expected to solve it), `isAskedBy`, `isAnsweredBy`, `hasResult` and `hasStatus` (for queries), and `narrativeRole` (for failure narratives). For example, `NoIK` is restricted to `describesAsCause` only `IK`, and `ReachabilityFailure` is linked through a `FailureNarrative` to the diagnoses `NoIK`, `CollisionWithFixedObject` and `CollisionWithMovableObject`.

`failure_ontology/owl/example.owl` (IRI `http://www.ease-crc.org/ont/fail-example`) imports the ontology and defines seven example classes about communication tasks and an electric motor, such as `CommTaskTimeout` and `ElectricMotorFailure`.

## Repository layout

| Path | Content |
|---|---|
| `README.md` | This file |
| `failure_ontology/` | Catkin package that holds the ontology |
| `failure_ontology/owl/failure_geom.owl` | The failure interpretation ontology (RDF/XML) |
| `failure_ontology/owl/example.owl` | Example classes that import the ontology |
| `failure_ontology/package.xml` | Package manifest (package name `geom_ontology`, version 1.0.0) |
| `failure_ontology/CMakeLists.txt` | Install rule that copies `owl/` to the package share directory |
| `failure_ontology/LICENSE` | GNU Lesser General Public License, version 3 |
| `failure_ontology/README.md` | Placeholder |
| `mujoco_example/run.py` | MuJoCo example: scenes, planning checks, pick execution, detection, report |
| `mujoco_example/ontology.py` | Queries on `failure_geom.owl` with rdflib |
| `mujoco_example/symptom_map.json` | Mapping from simulation observations to ontology class names (not part of the ontology) |
| `mujoco_example/requirements.txt` | Python dependencies of the example |
| `mujoco_example/demo.mp4` | Recording of one run of the example |
| `mujoco_example/README.md` | Documentation of the example |

## Original system

The original content of the repository is the ontology itself, packaged for ROS 1 as a catkin package. `package.xml` declares catkin as the only build dependency. The package contains no nodes, launch files, service or message definitions, and no Prolog code.

To use the OWL files directly, open `failure_ontology/owl/failure_geom.owl` in an OWL editor or load it with an OWL library. The files were written with the OWL API (version 4.2.8). The ontology imports two external ontologies by IRI, which a tool must be able to resolve to load the full class hierarchy:

| Import | IRI |
|---|---|
| DUL | `http://www.ontologydesignpatterns.org/ont/dul/DUL.owl` |
| ROS | `http://www.ease-crc.org/ont/ROS.owl` |

To use it as a catkin package, place `failure_ontology/` in the `src` directory of a catkin workspace and build the workspace. The repository does not state which ROS distribution it was written for. Note the following before building:

- `CMakeLists.txt` names the project `failure_ontology`, while `package.xml` names the package `geom_ontology`. One of the two needs to be changed so that they match.
- `CMakeLists.txt` uses `${CATKIN_PACKAGE_SHARE_DESTINATION}` but does not call `find_package(catkin REQUIRED)` and `catkin_package()`, which define that variable. These calls need to be added for the install rule to work.

The repository does not include the planner, reasoner or robot software that used the ontology, and does not say how the ontology was loaded there.

## Status and limitations

- The MuJoCo example was verified on 1 December 2026 from a fresh clone in a clean virtual environment (macOS arm64, Python 3.11, mujoco 4.1.0, installed from `mujoco_example/requirements.txt`): the headless run and the `--record` run both pass. With the viewer (`mjpython mujoco_example/run.py --view`) it also passes.
- This is research code. The ontology was written for use with ROS 1 tooling; the catkin package was not built in the environment used to prepare this README.
- The MuJoCo example was run with Python 3.11, mujoco 4.0.1 and 4.1.0, and rdflib 7.6.0 on macOS, headless, with video recording and with the viewer (`mjpython` on macOS). It was not run on other platforms.
- The example reads the asserted axioms of `failure_geom.owl` with rdflib. It does not run an OWL reasoner and does not load the imported ontologies, so imported classes appear by name only.
- The example covers geometric failures and two execution failures of a pick. Hardware failures, software-agent failures, placement failures and motion planning failures are in the ontology but not in the example.
- The ontology states that every failure diagnosis is treated by some `FailureSolver`, but defines no specific solvers or recovery strategies. Diagnoses are linked only to `ReachabilityFailure`, `PlacementFailure` and `MotionPlanningFailure`.
- `example.owl` is not used by the MuJoCo example.

## License

`failure_ontology/LICENSE` contains the GNU Lesser General Public License, version 3. `failure_ontology/package.xml` declares the license as BSD. The two statements differ; the repository has no license file at the top level.

## Author

[Mohammed Diab](https://github.com/MohammedDiab1)
