# MuJoCo example: interpreting pick failures with the failure ontology

A Universal Robots UR5e with a Robotiq 2F-85 gripper in MuJoCo is asked six
times to grasp a box with a top-down grasp and lift it by 15 cm. One attempt succeeds and five fail for different
reasons. Each failure is detected from simulation data and then looked up in
`failure_ontology/owl/failure_geom.owl`. For every failure the script prints
the matching ontology classes, their superclasses, and the cause and treatment
restrictions the ontology holds for them.

`demo.mp4` in this directory is a recording of one run (34 s).

## Scenarios

| Scenario | What happens in simulation | Symptom class | Diagnosis class |
|---|---|---|---|
| `nominal_pick` | box is lifted 14.6 cm and held | none | none |
| `target_out_of_reach` | box 1.10 m from the base, IK does not converge from any of 24 seeds (residual about 210 mm) | `ReachabilityFailure` | `NoIK` |
| `fixed_wall_at_grasp` | a fixed wall 1 cm from the box; a finger pad intersects it at the grasp pose | `ReachabilityFailure` | `CollisionWithFixedObject` |
| `loose_block_at_grasp` | a free block 1 cm from the box; a finger link intersects it at the grasp pose | `ReachabilityFailure` | `CollisionWithMovableObject` |
| `slippery_box` | both fingers close on a 0.5 kg box with friction 0.01; it stays on the floor when the gripper lifts | `ObjectLost` | none in the ontology |
| `grasp_pose_offset` | the commanded grasp pose is 6 cm beside the box; the gripper closes on nothing | `ConfigurationNotReached` | none in the ontology |

## Run

From the repository root:

```
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py
```

This runs headless, takes about one second, and exits with status 0 only if
every scenario gave the expected class. Options:

- `--record out.mp4` renders offscreen and writes a video (about 8 s).
- `--view` opens the MuJoCo viewer and runs in real time. On macOS the viewer
  needs `mjpython` instead of `python`: `mjpython mujoco_example/run.py --view`.
- `--only NAME` runs a single scenario.

The UR5e and 2F-85 models come from the `robot_descriptions` package, which
downloads MuJoCo Menagerie on first use. `run.py` attaches the gripper to the
`attachment_site` on the UR5e flange with `MjSpec.attach` and uses the contact
options of the 2F-85 model (elliptic cone, impratio 10). Tested with Python 3.11, mujoco 4.0.1,
rdflib 7.6.0 on macOS.

## Expected output

Shortened; the `owl` block is printed for each failure.

```
ontology: failure_geom.owl  (564 triples, read with rdflib)

[1/6] nominal_pick: box in reach, nothing in the way
  sim   | box at (-0.13, 0.55, 0.03), commanded grasp at (-0.13, 0.55, 0.04)
  sim   | IK query: solved (24 seeds, best position residual 0.2 mm)
  sim   | collision query on the approach: free
  sim   | execution: fingers on box after closing: both (pad gap 39.8 mm), box rise 14.6 cm of 15 cm (peak 14.6 cm), held at end: yes
  detect| success
  owl   | no failure detected, nothing to look up
  check | expected none, got none: ok

[2/6] target_out_of_reach: box 1.10 m from the base
  sim   | box at (-0.13, 1.10, 0.03), commanded grasp at (-0.13, 1.10, 0.04)
  sim   | IK query: no solution (24 seeds, best position residual 209.5 mm)
  sim   | execution: not started (planning failed)
  detect| ik
  owl   | failed query  IKQuerying  (isAnsweredBy only IK), status individual 'fail'
  owl   | diagnoses with describesAsCause only IK: NoIK
  owl   | symptom   ReachabilityFailure
  owl   |           comment: A physical Agent cannot reach a physical object.
  owl   |           superclasses: CapabilityFailure, PhysicalFailure, InceptionFailure (= PlanningPhase), FailureSymptom, DUL:EventType
  owl   |           diagnoses the ontology lists for it: CollisionWithFixedObject, CollisionWithMovableObject, NoIK
  owl   | diagnosis NoIK
  owl   |           superclasses: GeometricFailureDiagnosis, FailureDiagnosis, DUL:Diagnosis
  owl   |           describesAsCause only IK
  owl   |           describesAsCause some GeometricComponent  [inherited from GeometricFailureDiagnosis]
  owl   |           describesAsCause only GeometricComponent  [inherited from GeometricFailureDiagnosis]
  owl   |           describesAsTreatment some FailureSolver  [inherited from FailureDiagnosis]  [no subclasses or individuals in the ontology]
  check | expected ReachabilityFailure / NoIK, got ReachabilityFailure / NoIK: ok

...

[5/6] slippery_box: box with near-zero friction, 0.5 kg
  sim   | execution: fingers on box after closing: both (pad gap 38.6 mm), box rise 0.0 cm of 15 cm (peak 0.0 cm), held at end: no
  detect| object_held_then_lost
  owl   | symptom   ObjectLost
  owl   |           superclasses: PhysicalFailure, ResourceDepletionFailure, FailureSymptom, PerformanceFailure (= ExecutionPhase), DUL:EventType
  owl   |           diagnoses the ontology lists for it: none
  owl   | diagnosis none: the ontology links no diagnosis, cause or treatment to this symptom
  check | expected ObjectLost, got ObjectLost: ok

...

PASS: 6/6 scenarios gave the expected ontology class (0.8 s)
```

## How it works

Files:

- `run.py` builds the scenes, runs the planning checks and the pick, detects
  the outcome and prints the report.
- `ontology.py` reads `failure_geom.owl` with rdflib and answers the queries
  below. No reasoner is used.
- `symptom_map.json` is the only place where simulation observations are tied
  to ontology class names. It is not part of the ontology.

Planning phase, computed on the MuJoCo model before any motion:

1. IK query: damped least squares IK (position and orientation, 6 joints) for
   the pad-centre frame at the grasp and pre-grasp poses, from the home
   configuration and 23 random seeds, 300 iterations each.
2. Collision query: 11 configurations on the joint-space line from pre-grasp
   to grasp are tested with MuJoCo contact detection, gripper open. A hit is
   labelled fixed or movable depending on whether the other body has a free
   joint.

Execution phase, only if both queries succeed: the arm is driven through
home, pre-grasp, grasp, close, lift with the position actuators of the model
(plus a gravity feed-forward term on the arm). Finger contacts with the box
after closing, the gap between the pads, and the rise of the box are recorded.

Interpretation:

- A failed query is named by its ontology class (`IKQuerying`,
  `CollisionQuery`). The component that answers it is read from the
  `isAnsweredBy` restriction of that class (`IK`, `CollisionChecker`). The
  candidate diagnoses are the classes whose `describesAsCause` restriction
  names that component. They are intersected with the diagnoses that the
  ontology lists for the symptom `ReachabilityFailure` (read from its
  `FailureNarrative` / `FailureExplanation` axiom). For a collision this
  leaves two classes, and the fixed/movable label from the simulation picks
  one.
- An execution failure is mapped directly to a symptom class by
  `symptom_map.json`.
- Superclasses, equivalent classes (`InceptionFailure = PlanningPhase`,
  `PerformanceFailure = ExecutionPhase`), comments, `describesAsCause` and
  `describesAsTreatment` fillers are then read from the OWL file.

## What comes from the ontology and what does not

Read from `failure_geom.owl`:

- classes `ReachabilityFailure`, `ObjectLost`, `ConfigurationNotReached`,
  `NoIK`, `CollisionWithFixedObject`, `CollisionWithMovableObject`,
  `IKQuerying`, `CollisionQuery`, `IK`, `CollisionChecker`, `FailureSolver`
  and all their superclasses;
- properties `isAnsweredBy`, `describesAsCause`, `describesAsTreatment`,
  `narrativeRole` (with `DUL:classifies`) as used in class restrictions;
- `rdfs:subClassOf`, `owl:equivalentClass`, `rdfs:comment`;
- the existence of the individual `fail` (a `QueryingStatus`).

Written for this example:

- the simulation, the IK solver, the collision test and the thresholds that
  decide the outcome (a box rise of at least 10 cm with both fingers in
  contact counts as success);
- the choice that a failed reach-to-grasp check is a `ReachabilityFailure`;
- the fixed/movable rule that separates the two collision diagnoses;
- the choice of `ObjectLost` for "held after closing, not held after the
  lift" and of `ConfigurationNotReached` for "motion completed, box never
  held, box not at the goal height". These follow the class comments but are
  a reading of them, not something the ontology states.

## Limits

- The ontology contains no specific recovery strategies. Every
  `FailureDiagnosis` has `describesAsTreatment some FailureSolver`, and
  `FailureSolver` has no subclasses or individuals, so the script can only
  report that a failure solver is expected, not which action to take. The
  example does not perform any recovery.
- The ontology links diagnoses only to `ReachabilityFailure`,
  `PlacementFailure` and `MotionPlanningFailure`. `ObjectLost` and
  `ConfigurationNotReached` have no diagnosis, cause or treatment axioms, so
  for the two execution failures only the symptom class and its superclasses
  are printed.
- No OWL reasoner is run and no individuals are created. The script reads the
  asserted class axioms and walks the named-superclass hierarchy. The imports
  (DUL, ROS) are not loaded, so imported classes are shown by name only and
  their own superclasses are not listed.
- Only `failure_geom.owl` is used. `example.owl` (communication and electric
  motor examples) is not.
- Hardware and software-agent failures, placement failures
  (`PlacementFailure`, `NoFeasiblePlacement`) and motion planning failures
  (`MotionPlanningFailure`, `HardPlanningProblem`) are not covered. There is
  no motion planner; only the straight approach segment is checked for
  collisions.
- The failures are set up on purpose by the scene (distance, obstacle,
  friction, pose offset). Detection uses simulator ground truth (contacts,
  object pose), not sensors.
- In `slippery_box` the box does not leave the floor: both pads are on it
  after closing and slide up along it when the lift starts. With Coulomb
  friction and a fixed grip force the outcome is a threshold: in a sweep of the
  box friction (0.5 kg box) it stayed on the floor up to 0.052 and was lifted
  and held from 0.054, with no range in which it is lifted and then dropped.
- The out-of-reach case was also tried once with 400 random seeds; none
  converged (best residual 188 mm). The reach limit for this grasp lies
  between 0.90 m and 0.95 m.
