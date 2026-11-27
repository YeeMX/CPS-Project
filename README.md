# DASE-7139 Cyber Physical Systems — Project

Course work for **DASE-7139 Cyber Physical Systems**, Department of Data and Systems Engineering,
The University of Hong Kong.

## Final project (repository root)

Autonomous maze navigation, obstacle avoidance and photo taking with a mobile robot
(ROS Kinetic, single ROS node in Python).

| File | Description |
| --- | --- |
| `bug_maze_acml_Astar_bug0.py` | Control node: AMCL pose handling, 5 cm occupancy grid, A* planner, look-ahead path follower, safety layer, photo module, sonar-only Bug0 fall-back |
| `finalproject_groupE_ymx.docx` | Final project report (Part A group report, Part B individual report, appendices) |
| `Final Project.pdf` | Course brief: maze layout, procedure, scoring |
| `final_project_7139_groupE.mp4` | Demonstration video |
| `maze_photo.jpg` | Photo taken at the photo spot |
| `sync_robot_time.sh` | Helper script: synchronise the robot clock |
| `仿真.txt` | Run notes: Gazebo simulation |
| `真实小车运行.txt` | Run notes: commands for the real robot |

## Simulation seed

`finalprojectseed/` — Gazebo world and map used for the final project:
`maze_seed1.world`, `1maze_seed1.world`, `maze_map.pgm`, `maze_map.yaml`, `bug_maze.py`.

## Lab work

| Folder | Content |
| --- | --- |
| `project1/` | Labs 1–4: open-loop / closed-loop motor control, encoder data, `controller.py`; report `YeMingXin_7139_Lab1-4.pdf` |
| `project2/lab5/` | PID tuning data |
| `project2/lab6/` | Occupancy map (`map_name.pgm`) |
| `project2/lab7/` | Bug algorithm (`ymxbug_alg.py`) and screenshots |
| `project2/` | Lab report: `totallab.pdf` |

## Not included

`project2/lab7/螢幕錄製 2026-11-04 205914.mp4` (193 MB) exceeds GitHub's 100 MB per-file
limit and is excluded by `.gitignore`.
