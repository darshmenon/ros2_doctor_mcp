# Fault scoreboard

23 of 23 injected faults were named by the doctor that owns them; 5 of 5 healthy controls stayed free of errors and warnings.

Synthetic graphs (the fake Nav2, arm and camera from each doctor's integration tests): this measures the rules on the fault patterns they model, not recall on a real robot.

| Doctor | Scenario | Expected | Reported | Result |
|---|---|---|---|---|
| nav2_doctor | healthy, moving | nothing (control) | nothing | pass |
| nav2_doctor | exploring, goals succeed one after another | nothing (control) | nothing | pass |
| nav2_doctor | moving during a goal | nothing (control) | nothing | pass |
| nav2_doctor | all TF freezes | `TF_FREEZE` | `TF_FREEZE` | pass |
| nav2_doctor | odom to base_link TF edge dies | `TF_EDGE_STALE` | `TF_EDGE_STALE` | pass |
| nav2_doctor | odom stops | `ODOM_STALE` | `ODOM_STALE` | pass |
| nav2_doctor | scan stops | `SCAN_STALE` | `SCAN_STALE` | pass |
| nav2_doctor | controller_server inactive | `NODE_INACTIVE` | `NODE_INACTIVE` | pass |
| nav2_doctor | goals keep being cancelled | `GOAL_FLAPPING` | `GOAL_FLAPPING` | pass |
| nav2_doctor | cmd_vel zero during a goal | `CMD_ZERO` | `CMD_ZERO` | pass |
| nav2_doctor | nobody listens to cmd_vel | `NO_CMD_SUBSCRIBER` | `NO_CMD_SUBSCRIBER` | pass |
| nav2_doctor | cmd_vel moving but odom frozen | `CMD_NO_MOTION` | `CMD_NO_MOTION` | pass |
| nav2_doctor | wrong namespace | `TF_NONE` | `NODE_MISSING`, `ODOM_NONE`, `SCAN_NONE`, `TF_NONE` | pass |
| armdoc | healthy arm | nothing (control) | nothing | pass |
| armdoc | joint_states freeze | `JOINT_STATES_STALE` | `JOINT_STATES_STALE` | pass |
| armdoc | arm controller inactive | `CTRL_INACTIVE` | `CTRL_INACTIVE`, `NO_ACTIVE_ARM_CTRL` | pass |
| armdoc | trajectory executing but joints do not move | `TRAJ_STALLED` | `TRAJ_STALLED` | pass |
| armdoc | move_group without a planning scene | `NO_PLANNING_SCENE` | `NOISY_JOINTS`, `NO_PLANNING_SCENE` | pass |
| armdoc | MoveIt goal aborted | `MOVEIT_PLAN_FAILED` | `MOVEIT_PLAN_FAILED` | pass |
| armdoc | move_group logs an unreachable controller action | `LOG_ACTION_NOT_CONNECTED` | `LOG_ACTION_NOT_CONNECTED` | pass |
| percept_doctor | healthy camera | nothing (control) | nothing | pass |
| percept_doctor | very dark image | `IMAGE_DARK` | `IMAGE_DARK` | pass |
| percept_doctor | pixels frozen, real clock | `IMAGE_FROZEN` | `IMAGE_FROZEN` | pass |
| percept_doctor | pixels frozen, sim clock | `IMAGE_STATIC` | `IMAGE_STATIC` | pass |
| percept_doctor | camera stops | `STREAM_STALE` | `STREAM_STALE` | pass |
| percept_doctor | no camera_info | `NO_CAMERA_INFO` | `NO_CAMERA_INFO` | pass |
| percept_doctor | mostly invalid depth | `DEPTH_POOR` | `DEPTH_POOR` | pass |
| percept_doctor | nothing on the namespace | `NO_SENSORS` | `NO_SENSORS` | pass |
