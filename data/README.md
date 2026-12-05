# Data

```
data/
  recordings/subject_XX_trial_Y.mcap       ROS 2 bag (MCAP, ROS 2 Jazzy)
  motion_capture/subject_XX_trial_Y.mot    reference joint angles
  motion_capture/subject_XX_trial_Y.csv    motion-capture export
  module_outputs/subject_XX_trial_Y_<module>.csv
                                           the paper's estimates, paired with the reference
  time_offsets.yaml                        aligns the motion capture with the recording
  SHA256SUMS                               checksums: `sha256sum -c SHA256SUMS` in this folder
```

There are 20 recordings: participants 1–10, trials A and B. To run the EKF on one, from this
folder:

```bash
ros2 launch arm_pose_estimation arm_pose_estimation.launch.py subject_id:=1 trial:=A \
    bag:=$PWD/recordings/subject_01_trial_A.mcap
```

## Motion capture

`time_offsets.yaml` gives, for each recording, the recording time of motion-capture time 0: a
`.mot` or `.csv` row at time `t` is at recording time `t + time_offset`.

The `.mot` columns that are the reference for the 7 estimated joints:

| `.mot` column | joint of the arm model | sign |
|---|---|---|
| `elv_angle` | `jRightShoulder_elv_angle` | + |
| `shoulder_elv` | `jRightShoulder_shoulder_elv` | + |
| `shoulder_rot` | `jRightShoulder_shoulder_rot` | + |
| `elbow_flexion` | `jRightElbow_rotz` | + |
| `pro_sup` | `jRightElbow_roty` | + |
| `flexion` | `jRightWrist_rotx` | + |
| `deviation` | `jRightWrist_rotz` | − |

- Units: degrees (`inDegrees=yes`), **except `flexion` and `deviation`, which are in radians.**
- Match columns by name: `deviation` comes before `flexion`.

## Module outputs

One file per recording and module, each row paired with its motion-capture reference.

| `<module>` | |
|---|---|
| `fused` | the EKF with robot and camera measurements |
| `robot` | the EKF with robot measurements only |
| `camera` | the EKF with camera measurements only. It does not observe pronation–supination or the wrist (`jRightElbow_roty`, `jRightWrist_rotx`, `jRightWrist_rotz`) |
| `ik` | the inverse-kinematics baseline (MoveIt 2, KDL plugin) |

Columns: `time`, then for each of the 7 joints `gt_position.<joint>`, `est_position.<joint>`,
and after them `gt_velocity.<joint>`, `est_velocity.<joint>`.

- `time`: recording time in s (every recording starts at 1000 s). One row per estimate: every
  EKF cycle for `fused`, `robot` and `ik` (about 59 Hz), every camera frame for `camera` (15 Hz).
- Positions in degrees, velocities in degrees per second, joints as in the table above.
- `gt_*`: the motion-capture reference, with the sign of the table above and in degrees for all
  seven joints. `nan`: no reference for that row.
- `est_*`: the module's output.
