---
venue: IROS
year: 2025
repo: xiexiexiaoxiexie__Intelligent-LiDAR-Navigation-LLM-as-Copilot
url: https://github.com/xiexiexiaoxiexie/Intelligent-LiDAR-Navigation-LLM-as-Copilot
commit: a0fc234
paper: "Intelligent LiDAR Navigation: Leveraging External Information and Semantic Maps with LLM as Copilot"
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/ (entrypoint.sh, check_archives.py, osmag_data.py, replay_planner.py, run_gazebo.py, trial_driver.py, planner_node.py, recorded_llm.py, merge_world.py, robot_description.sh, gazebo_trial.launch)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled (osmAG map, 4 Gazebo worlds, recorded runs and GPT-4o answers of the 37 trials)
demo: "default: Tables I and II from the authors' archives and the authors' planner fed with the recorded GPT-4o answers; option gazebo: closed loop with move_base in the 4 cases"
run_command: docker build -t osrr/intelligent-lidar-navigation:demo . && docker run --rm --network none osrr/intelligent-lidar-navigation:demo
result: partial
result_detail: "No LLM was run, the recorded GPT-4o answers were replayed. Gazebo: 37/37 trials reach the goal, 0 enter a closed area, mean paths 196.2/129.2/239.6/220.2 m (Table II 192.5/126.5/236.3/214.7, +1.4 to +2.6 %). Planner replay: 89/95 recorded area paths identical (93.7 %, below the 95 % set beforehand), so criterion C2 failed; the default demo prints it as NOT MET. The 37 Gazebo trials ran on the first machine only; two of them and the replay were repeated on a second machine"
fixes: "missing / in osm_path_prefix (in the image); undefined global ax defined by a wrapper; authors' paths and interpreter recreated; own launch file (the released one names another package and archive_node.py) and trial driver; wall boxes merged into one static model; 6 m LiDAR with minimum range 0.20 m, depth camera removed; local proxy with the recorded LLM answers"
image_size: 5.05 GB
build_minutes: 5
work_minutes: 95
date: "2026-12-24"
---

## Summary

The method plans on a textual topometric map (osmAG) with A*. GPT-4o gives a cost to each door from past experience
and accepts or rejects the planned path given campus notifications; `move_base` executes the path in Gazebo.

**No LLM was run.** The authors ship the GPT-4o answers of their 37 trials, and those answers were given back to their
nodes. This replication therefore tests the planner and the navigation, not the LLM: the door costs and the path
verdicts are the authors' recordings.

| Check (criterion written before the first run) | Result |
| --- | --- |
| C1: Table II "our method" recomputed from the authors' archives, within 0.1 m | PASS, equal in the 4 cases |
| C2: authors' planner fed with the recorded messages, at least 95 % of 95 area paths identical | **FAIL**, 89/95 = 93.7 % |
| C3: Gazebo closed loop: all 37 trials reach the goal, none enters a closed area, case means within 10 % of Table II | PASS, 37/37, 0, +1.4 to +2.6 % |

The result is `partial`: the LLM, a core component, was replaced by its recorded answers, and C2 failed. The threshold
was not changed.

## Repository

HEAD a0fc234. ROS 1 package `osmAG_intelligent_navigation`: nodes `PassageCostEvaluator.py`, `osmAGPathPlanning.py`
and `NavigationEventMonitor.py`, the map, 4 worlds, and in `scripts/cases` the recorded runs (topics, LLM answers with
the authors' correct/wrong labels, odometry), the two `move_base` baselines and 40 DeepSeek-V3 answers. No Docker files.

Not in the repository: the 6 m LiDAR model, the two ablation runs, the multi-floor case, and two names used by
`robot2.launch`:

- `archive_node.py`. The author writes in issue #1 that it only saves topics and can be deleted from the launch file.
- the package `mobile_manipulator_body` (issue #2, open). `robot2.launch` takes only two files from it, and both are in this
  repository (`config/mobile_two_robot.rviz` and `worlds/case2_with_collision.world`). With the package name replaced by
  `osmAG_intelligent_navigation`, `roslaunch --nodes` resolves the file; as released it does not. We did not run the nodes
  that way.

We found neither of the two nor the LiDAR model in the authors' other public repositories (`osmAG-LLM`, `STAR-Center/osmAG`).

## Steps

1. Read the paper (arXiv 2409.08493) and the archives, and wrote the three criteria.
2. `docker/check_archives.py` recomputes the tables from the archives (C1).
3. Built the image. The scripts hard-code `/home/xiefujing/catkin_ws` and a conda interpreter, both recreated. Python
   packages follow `intelligent_navigation.yml` or the last version for Python 3.8 (the authors used 3.11).
4. Two defects stop the released planner; both were worked around without editing tracked files:
   - `config.json` has no `/` after `osmAG/real`, and the scripts join folder and file name with `+`, so they look for
     `osmAG/real2F_ShanghaiTech_merge_utm.osm`. The scripts change to the authors' workspace themselves, so the folder from
     which they are started makes no difference (tested with three). Fixed in the image only.
   - `map_drawer.py:682` uses a global `ax` that is never defined there, by an import or by a caller (NameError at the first
     plan); a wrapper defines it. It is only needed to draw labels: with any axes the path of the test trial is the recorded one.
5. `docker/replay_planner.py` calls the authors' callbacks with the recorded door costs, verdicts, `move_base` failures
   and robot poses, and compares each published area path (C2). A first full run printed `92/95` because it counted
   three None/None pairs (no path recorded, none published) as matches. The right count from the saved results is
   89/95. The counter was corrected and case 2 rerun with the final script (19/24 again).
6. Gazebo closed loop: the authors' nodes, `move_base` and a local proxy that returns the recorded answers. Fixes:
   - The released world (about 1850 one-box static models) ran at about 0.2 times real time. The same boxes at the
     same poses were merged into one static model; the visuals are dropped.
   - The paper has a 6 m LiDAR and the stock TurtleBot3 Waffle 3.5 m. With any range above 3.5 m Gazebo reported random
     hits about 0.12 m ahead, on the camera housing. The costmaps of the paper never clear, so `move_base` aborted. The
     minimum range was raised from 0.12 to 0.20 m. The depth camera sensor is removed (no display).
   - First complete trial (case 2, trial 8): goal reached, 116.2 m (recorded 111.8 m).
7. The 37 trials (C3) were then run with the same image and the commands below (`--rtf 5 --cpus=2 --memory=6g`, two cases
   at a time, machine load 10 to 40). They ran unattended for 6 h 10 min (2026-12-23 19:17 to 2026-12-24 01:28), 12.0 h of
   trial time in total. The logs and result files were read afterwards.
8. One trial took another route than recorded (case 1, trial 6). A short planner replay explained it (see Result).
9. For the pull request, on a second machine: image built again, default demo and two Gazebo trials repeated, and each remark
   about the code tested alone with the authors' unmodified functions (see the reviewer note). After the results were known,
   the default demo was changed: it now exits with 0 when everything ran, prints C2 per case, and prints our original
   criterion as `NOT MET`. The replayed messages and the comparison are the same as before.

## Result

**C1, authors' archives.** Mean path length in metres:

| | Case 1 | Case 2 | Case 3 | Case 4 |
| --- | --- | --- | --- | --- |
| Our method, Table II | 192.5 | 126.5 | 236.3 | 214.7 |
| Our method, from the archives | 192.5 | 126.5 | 236.3 | 214.7 |
| move_base, Table II / archives | 347.3 / 347.3 | 202.2 / 237.8 | 398.5 / 398.5 | 267.5 / 267.5 |
| move_base without clearing, Table II / archives | 220.1 / 220.1 | 158.7 / 158.7 | 248.1 / 248.1 | 183.1 / 183.1 |

Baseline runs that did not reach the goal are left out (4, the same ones as the black boxes of Fig. 5). The only difference is
the case 2 baseline. There, trials 7 and 8 failed. The value of the paper, 202.2 m, is obtained only if trial 3 is left out
instead, which reached the goal, and 7 and 8 are kept (202.15 m; no other subset of the 8 runs has a mean that rounds to
202.2). In case 3 the failed run is trial 3, so perhaps the same index was used for both; this is a guess. With 237.8 m the
advantage of the authors' method would be larger. Baseline runs entering a closed area: 25 of 74, as in the paper.

Table I was only recounted from the authors' hand labels: GPT-4o 90/95 = 0.947 (paper 0.96), DeepSeek-V3 37/40 = 0.925
(paper 0.93). One of the five GPT-4o entries labelled wrong is the one overwritten by a path (see Limitations); without it, 90/94 = 0.957.

**C2, planner replay.** 89 of 95 area paths identical: 32/32, 19/24, 23/24 and 15/15 by case; 80/81 before any
`move_base` failure and 9/14 after one. The 6 differences:

- Case 2, trials 3 and 5 (starts E1c-F1-08 and E1c-F1-05, 1 path each), after a `move_base` failure near the goal: the released code
  raises `NetworkXNoPath`. The archived failure message gives "outside" as the current area, but the archived odometry is
  5.5 m inside the building outline (in E1d-F1-COR-03), and `cal_outside_pose_2_passage` finds no way out of the building.
  This does not depend on our choice of the pose: every pose from 3 s before to 2 s after the failure gives the same
  error. The archive has a path at this point, so the authors' runs may come from another version of the code. Not confirmed.
- Case 3, trial 1 (1 path): the recorded path appears if the door `E1-F1-COR-01_to_E1c-F1-COR-01` is marked closed. The
  shipped experience file has a "fail" for that door that is not in the archive. An earlier run that was not archived?
  Not confirmed.
- Case 2, trial 1, after a failure (3 paths): marking `E1-F1-COR-01_to_outside` or `_to_outside_2` closed gives the
  first of the three. Cause not confirmed.

**C3, Gazebo closed loop** (all 37 trials on the first machine):

| | Case 1 | Case 2 | Case 3 | Case 4 | Total |
| --- | --- | --- | --- | --- | --- |
| Trials that reached the goal (`navigation_result` True) | 13/13 | 8/8 | 8/8 | 8/8 | 37/37 |
| Trials entering a closed area | 0 | 0 | 0 | 0 | 0 |
| Mean path (m) | 196.2 | 129.2 | 239.6 | 220.2 | |
| Table II "our method" (m) | 192.5 | 126.5 | 236.3 | 214.7 | |
| Difference | +1.9 % | +2.1 % | +1.4 % | +2.6 % | |
| Final area path as recorded | 12/13 | 5/8 | 8/8 | 8/8 | 33/37 |
| All area paths as recorded | 12/13 | 5/8 | 7/8 | 8/8 | 32/37 |
| LLM answers replayed, of which hand-written rule | 45, 1 | 28, 2 | 32, 1 | 23, 0 | 128, 4 |
| Trials with a door failure and a new plan | 1 | 4 | 1 | 0 | 6 |

```
[gazebo] case1: 13/13 trials reached the goal, 0 entered a closed area, mean path 196.2 m
[gazebo] Table II 'our method' 192.5 m, difference +1.9 %
[demo] RESULT: PASS
[gazebo] case2: 8/8 trials reached the goal, 0 entered a closed area, mean path 129.2 m
[gazebo] Table II 'our method' 126.5 m, difference +2.1 %
[demo] RESULT: PASS
[gazebo] case3: 8/8 trials reached the goal, 0 entered a closed area, mean path 239.6 m
[gazebo] Table II 'our method' 236.3 m, difference +1.4 %
[demo] RESULT: PASS
[gazebo] case4: 8/8 trials reached the goal, 0 entered a closed area, mean path 220.2 m
[gazebo] Table II 'our method' 214.7 m, difference +2.6 %
[demo] RESULT: PASS
```

- **Hand-written rule** (reject if the path crosses a closed area): 4 of 91 path verdicts, for paths with no recorded
  answer. Case 1 trial 6 and case 2 trial 1 (both accepted), case 2 trial 2 and case 3 trial 1 (both rejected). The 37
  door-cost answers and the other 87 verdicts are recorded ones.
- **Different final path in 4 trials.** Case 2 trial 1 is the C2 difference. In case 2 trials 3 and 5 the archive has a
  late failure and a new plan near the goal, which did not happen here. In case 1 trial 6 the path was 238.1 m instead
  of 254.3 m: the released code keeps the "try to avoid" areas of earlier trials, because
  `RobotNavigation.__init__` has a mutable default argument (`areas_try_to_Avoid=[]`). The authors ran several trials
  in one process; here the nodes restart for each trial. Replaying that trial in a new planner gives our path, and
  after trials 2 to 5 in the same planner gives the recorded one; if the list is emptied between the trials, our path comes
  back. Repeated on the second machine with the same outcome.
- **Anomalies.** One output per trial, so no sign of retries; no time limit reached and no crashed node. `move_base`
  often warned that it missed its 10 Hz rate. The tracebacks in the logs are the nodes being stopped at the end.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/xiexiexiaoxiexie__Intelligent-LiDAR-Navigation-LLM-as-Copilot.git
cd xiexiexiaoxiexie__Intelligent-LiDAR-Navigation-LLM-as-Copilot
docker build -t osrr/intelligent-lidar-navigation:demo .

# C1 and C2, 12 to 26 min with 2 CPUs; exit code 0 when everything ran. The last line is
# "[demo] RESULT: COMPLETED, 89/95 area paths identical, original criterion (at least 95%) NOT MET"
docker run --rm --network none osrr/intelligent-lidar-navigation:demo

# C1 only, a few seconds
docker run --rm --network none osrr/intelligent-lidar-navigation:demo archives

# C3, one trial (6 to 35 min)
mkdir -p out
docker run --rm --network none --cpus=2 --memory=6g -v "$PWD/out:/out" -u "$(id -u)" \
  osrr/intelligent-lidar-navigation:demo gazebo --case 2 --trials 8 --rtf 5

# C3, complete: cases 1, 2, 3, 4 took 3.9, 2.3, 3.0 and 3.0 h (two at a time, busy machine)
for n in 1 2 3 4; do
  mkdir -p out/case$n
  docker run --rm --network none --cpus=2 --memory=6g -v "$PWD/out/case$n:/out" -u "$(id -u)" \
    osrr/intelligent-lidar-navigation:demo gazebo --case $n --trials all --rtf 5
done
```

No GPU is used.

## Limitations / notes

- The LLM was not tested. Its door costs are fixed to the recordings, so the experience collected in our runs does not
  influence them, and Table I is a recount of the authors' labels.
- The baselines were not rerun in Gazebo. The ablations and the multi-floor case could not be attempted.
- Stand-ins of this replication: trial driver instead of `caseN.py` (all nodes restart for each trial), launch file,
  merged walls (`--original-world` keeps the released world), LiDAR minimum range 0.20 m, no depth camera, LLM proxy.
- One archived verdict (case 2, 128.32 s) had been overwritten by the path. C2 infers it from the next path; C3 uses
  the hand-written rule.
- The complete default demo was rerun on the first machine after the counter fix of step 5: 89/95 again, 23 min.
- The paper says that the system reaches the goals "reducing the total path length by 58% compared to baseline move base with
  obstacle layer clearing between trials, as shown in Table II". The four means of Table II add up to 770.0 m and 1215.5 m: the
  baseline is 58 % longer (80, 60, 69 and 25 % by case), which is a reduction of 37 % (45, 37, 41 and 20 %). So 58 % is
  right with the authors' method as the reference.
- Closed areas are checked with the robot position every 10 odometry messages against the area polygons. The same
  check on the archives gives the paper's count for the baselines (25).
- `work_minutes` is the agent's own time, without the 6 h of unattended trials.

## Reviewer note (2026-12-24)

Repeated on a second machine (CPU only, 2 CPUs per run, shared with other jobs, load 6 to 16). The 37 Gazebo trials ran on the
first machine only; we did not see their raw files here, and the numbers of C3 are the ones reported from there.

| | First machine | Second machine |
| --- | --- | --- |
| C1, tables from the archives | equal to Table II for the authors' method | the same numbers |
| C2, area paths identical | 89/95 (32/32, 19/24, 23/24, 15/15) | 89/95 (32/32, 19/24, 23/24, 15/15), 12 min; the same with the changed default demo (14 min, exit code 0) |
| Gazebo, case 2 trial 8 (recorded 111.8 m) | 116.2 m (first complete trial) | 122.5 m, goal reached, no closed area entered, 319 s |
| Gazebo, case 1 trial 12 (recorded 135.5 m) | not listed separately | 139.9 m, goal reached, no closed area entered, 373 s |

So a single trial can differ by several metres between runs (6 m for case 2 trial 8), more than the difference of the case means.
The denser odometry of our runs is not the reason: with one position every 1.67 s, as in the archives, 122.5 m becomes 122.2 m.

Single tests of the remarks:

- `config.json`: with the released file, `RobotNavigation` stops with `FileNotFoundError` from three start folders; with the
  final `/` it starts from all three.
- `ax`: case 2 trial 8 with the released module gives `NameError: name 'ax' is not defined` and no path. With `ax` defined, or with
  `plt.gca()` in its place, both area paths are the recorded ones.
- Default argument: a new `RobotNavigation` object starts with the area that was appended to the list of another one.
- Paper: Tables I and II and Fig. 5 were read from the page images, and both issues of the repository were read.

Corrected in this log: `archive_node.py` and `mobile_manipulator_body` were described as missing files that the launch file needs;
the first is optional and the files taken from the second are in the repository. The origin of the 202.2 m was found. The reason
of the `NetworkXNoPath` was checked for other robot poses.

The result stays **partial**: the LLM was not run and C2 failed.
