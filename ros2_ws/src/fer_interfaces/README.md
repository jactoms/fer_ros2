# fer_interfaces

Messages, services and actions of the FER manipulation platform. The contract between
the behavior trees and the servers that implement motion, gripper, world model and
grasp candidates. Depends only on `action_msgs`, `builtin_interfaces`,
`geometry_msgs`, `shape_msgs` and `std_msgs`.

This package is a public contract: renaming a field, changing its type or meaning, or
renumbering a constant is a breaking change.

## Interfaces

| Interface | Kind | Name | Served by | Called by |
|---|---|---|---|---|
| `MoveToPose` | action | `/motion/move_to_pose` | motion backend | BT |
| `MoveToJoints` | action | `/motion/move_to_joints` | motion backend | BT |
| `Follow` | action | `/motion/follow` | motion backend | BT |
| `CheckReachable` | service | `/motion/check_reachable` | motion backend | BT |
| `MoveGripper` | action | `/gripper/move` | `fer_gripper_server` | BT |
| `Grasp` | action | `/gripper/grasp` | `fer_gripper_server` | BT |
| `Release` | action | `/gripper/release` | `fer_gripper_server` | BT |
| `DetectObjects` | action | `/world_model/detect_objects` | `fer_world_model` | BT |
| `RefineObject` | action | `/world_model/refine_object` | `fer_world_model` | BT |
| `QueryObjects` | service | `/world_model/query_objects` | `fer_world_model` | BT, motion backend, gripper server, grasp planner |
| `SetObjectStatus` | service | `/world_model/set_object_status` | `fer_world_model` | `fer_gripper_server` |
| `GetGraspCandidates` | service | `/grasp/candidates` | `fer_grasp_planner` | BT |
| `GetPlaceCandidates` | service | `/place/candidates` | `fer_grasp_planner` | BT |
| `WorldObjectArray` | topic, latched | `/world_model/objects` | `fer_world_model` | RViz, monitoring |

Exactly one motion backend runs at a time; launch selects it.

## Rules

- **Units:** SI — m, rad, N, s.
- **Gripper width:** the full opening between the fingers, never the travel of one
  finger.
- **Frames:** poses are `PoseStamped` in any frame known to TF. A server converts a pose
  to `base` (the TF root) once, when it accepts the goal; a pose in `fer_hand_tcp` is relative to
  the hand at that moment.
- **Object pose:** the center of its `shape`, as defined by `shape_msgs/SolidPrimitive`.
  A GRASPED object's pose is in the frame of `held_by`.
- **Joint configuration:** `float64[7]`, joint 1 to 7, in rad.
- **Results:** every result starts with `Outcome`. Callers branch on `outcome.code`;
  `outcome.message` is for logs only.
- **Replacement:** a new goal on a server replaces the running one; the old goal ends
  `CANCELLED`. A motion goal ends `CANCELLED` once the arm is at rest; the next one plans
  from where the arm stopped.
- **World model writers:** only detection (`DetectObjects`, `RefineObject`) and
  `fer_gripper_server` (`SetObjectStatus`) change the world model. Everything else
  reads.

## Validation

Servers reject what the message types cannot exclude:

| Rule | Checked by | Outcome |
|---|---|---|
| `speed_scaling` in (0, 1] | motion backend | `INVALID_GOAL` |
| gripper width in [0, 0.08] m | gripper server | `INVALID_GOAL` |
| pose frame unknown to TF | motion backend, grasp planner (place target) | `INVALID_GOAL` |
| `Follow`: `target_timeout` not > 0 | motion backend | `INVALID_GOAL` |
| `Follow`: `orientation_mode` not one of `ORIENTATION_HOLD`, `ORIENTATION_FULL` | motion backend | `INVALID_GOAL` |
| unknown object id | motion backend, gripper server, world model, grasp planner | `NOT_FOUND` |
| `Grasp` on a non-FREE object, `Release` on a non-GRASPED object, `RefineObject` on a GRASPED object, `GetGraspCandidates` on a non-FREE or fixed object, `GetPlaceCandidates` on a non-GRASPED object | gripper server, world model, grasp planner | `INVALID_STATE` |

Every implementation of an interface passes the contract test of its server package.

## Behavior

- **Grasp:** marks the object GRASPED only when the measured width is within
  `tolerance` of `width`. On failure the gripper reopens and the world model is
  unchanged.
- **Release:** opens and confirms the width first, then marks the object FREE at its
  estimated pose (`source: release_estimate`).
- **Grasp watch:** while the gripper server holds an object, it sets the object LOST as
  soon as the grip is gone (slipped, taken out, or the hand opened by `MoveGripper`).
- **Detection:** an object that is not seen is not changed by the detection; it is
  listed in `not_seen`. An object still missing after the world model's removal timeout
  is removed; the timeout counts from the first detection that missed it, so nothing is
  removed while no detection runs. A detection that matches no FREE object takes over a
  LOST object of the same class before a new id is created. GRASPED objects are never
  changed by detection.
- **Objects are boxes:** `shape` is always a `BOX`, the bounding box as detected.
- **Grasp candidates:** poses in the object's frame; `width` and `force` go straight
  into `Grasp`. An empty list with `OK` means no side of the object fits the gripper.
- **Place candidates:** poses of `fer_hand_tcp` that put a GRASPED object at the target;
  the box bottom ends `place_clearance` above the target. Two candidates, the object
  turned 180° about the vertical.
- **CheckReachable:** plans the chained targets without moving; the first starts at the
  current state. Returns the joint configuration at each target.
- **Follow:** the exception to the frame rule above. The target arrives on `target_topic` as
  `nav_msgs/Odometry` (pose in its `header.frame_id`, transformed to `base` with TF if needed;
  velocity in `child_frame_id`, fed forward); the newest message is used in every control
  cycle, so the TCP follows the target while it moves. The goal has no end of
  its own: it runs until it is cancelled or replaced (`CANCELLED` once the arm is at rest,
  the normal end), or until the target is lost. A target that does not exist at goal start,
  or that is older than `target_timeout`, stops the arm and ends `NOT_FOUND`. The backend
  follows only while the goal (target · `offset`) is inside its workspace; outside it, the TCP
  holds where the goal left (it never moves along the edge towards the target), and the
  feedback `distance` stays the distance to the real goal. If the arm cannot move on (e.g.
  at a singularity, a joint limit or a collision), either stopped or much slower than
  commanded, for the backend's timeouts, the arm stops and the goal ends `UNREACHABLE`; a
  planned move (`MoveToJoints`) can free it. `speed_scaling` has no usable default here: 0
  (the default) is refused with `INVALID_GOAL`, so a client that forgets it is stopped instead
  of running at full speed. It is the fraction of the joints' velocity limits, and a lower
  value leaves the TCP behind a moving hand. `offset` is a `Vector3` (m) in the target frame. `orientation_mode`: `ORIENTATION_HOLD` (default)
  keeps the TCP orientation of the goal start and ignores the target's turning, also for the
  offset; `ORIENTATION_FULL` turns the TCP, and the offset, as the target turns from its
  goal-start orientation. Both start from the same pose, so the arm does not turn at goal
  start.
- **Motion outcomes:** the world model or the planner not answering → `TIMEOUT`; a failed
  execution (e.g. an inactive controller) → `EXECUTION_FAILED`; the arm in reflex or user
  stop → `ROBOT_ERROR`.

## Use

```xml
<depend>fer_interfaces</depend>
```

```cmake
find_package(fer_interfaces REQUIRED)
```

```python
from fer_interfaces.action import MoveToPose
from fer_interfaces.msg import Outcome
```

## License

Apache-2.0, see `LICENSE` at the repository root.
