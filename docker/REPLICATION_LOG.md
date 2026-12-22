---
venue: ICRA
year: 2026
repo: robotics-upo__DB-TSDF
url: https://github.com/robotics-upo/DB-TSDF
commit: 663c5a8
paper: "DB-TSDF: Directional Bitmask-based Truncated Signed Distance Fields for Efficient Volumetric Mapping"
languages: C++
ros: ROS 2 Humble
upstream_docker: Dockerfile works
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/evaluate.py, docker/demo/player.py, docker/demo/fetch_data.sh, docker/demo/legacy_mai.yaml, docker/demo/legacy_college.yaml
base_image: ubuntu:22.04 (upstream Dockerfile), demo layered on it
gpu_required: "no"
data: "downloaded MaiCity sequence 01 (in a 3.7 GB archive) with SHINE-Mapping ground truth (79 MB), and the SHINE-Mapping Newer College quad subset with ground truth (634 MB)"
demo: "db_tsdf_node maps MaiCity 01 and Newer College quad headless, exports the Marching Cubes mesh and scores it with the SHINE-Mapping evaluator used for Tables I and II"
run_command: "docker build -t db_tsdf_ros2:humble . && docker build -f docker/Dockerfile.demo -t db_tsdf_demo . && docker run --rm -v <data>:/data db_tsdf_demo fetch_data.sh mai college && docker run --rm -v <data>:/data db_tsdf_demo"
result: partial
result_detail: "Demo FAIL on the criterion fixed before the runs. Default branch (db_tsdf_16): MaiCity F 17.9 % (paper 96.6), Newer College F 61.2 % (91.3). legacy branch (paper version): Newer College F 89.0 %, Recall 92.2 % (92.4), C-L1 12.5 cm (9.9, limit 11.9); MaiCity F 27.7 %. Exported mesh is at fault on MaiCity: the voxel map itself scores F 92.9-94.2 %"
fixes: "headless start without RViz; bag started paused, as a precaution against losing the first scan; SHINE-Mapping evaluator added at a fixed commit; legacy and 32-bit branches built too (libceres-dev, libann-dev); own scan player for Newer College and legacy"
image_size: 4.4 GB
build_minutes: 8
work_minutes: 205
date: "2026-12-22"
---

## Summary

DB-TSDF builds a signed distance map from LiDAR scans with known poses, on the CPU only. The upstream Dockerfile builds
without changes, and the ROS 2 node maps both of the paper's datasets headless without losing a scan. The accuracy in
Tables I and II was measured with the SHINE-Mapping evaluator, as in the paper. It is reproduced only in part:

- **The default branch (`db_tsdf_16`), the version a user gets:** F-score 17.9 % on MaiCity (paper 96.6 %) and 61.2 % on Newer College (paper
  91.3 %). Both fail the criterion.
- **`legacy`, the version the paper describes:** on Newer College it comes close to Table II, with F-score 89.0 %
  (91.3 %) and Recall 92.2 % (92.4 %). It still fails the criterion, because C-L1 is 12.5 cm (paper 9.9 cm, limit
  11.9 cm). On MaiCity it gives an F-score of 27.7 % (96.6 %).

On MaiCity the fault is in the exported mesh, not in the map: the surface voxels that the node itself exports score
92.9 % (default branch) and 94.2 % (`legacy`), and meshing the `legacy` map without smoothing, with 5 hits instead of 50 and a
wider grid, gives 98.2 %. The mesh of the default branch encloses a slab about 25 cm thick around each surface, so both
of its faces lie more than 10 cm from the true surface. In `legacy` the smoothing before Marching Cubes erases every
surface that is one voxel thick, the road included. These extra scores were computed after the main
result was known: they explain the failure and do not change it. Result: **partial**.

## Repository

- One C++ node, `db_tsdf_node` (`src/db_tsdf_node.cpp`), with the map in `include/db_tsdf/tsdf3d_16.hpp` and
  `grid_16.hpp`; presets `config/mai.yaml` and `config/college.yaml`; a Dockerfile; MaiCity download scripts.
- No evaluation script and no reference results. The paper names the SHINE-Mapping pipeline for its tables.
- There are three code versions, and the default branch does not have the parameters given in the paper:

| | Paper | `legacy` (7062aa3) | `db_tsdf_32` (08af5ca) | default branch, `db_tsdf_16` (663c5a8) |
| --- | --- | --- | --- | --- |
| Distance mask | 32 bit | 32 bit | 32 bit | 16 bit |
| Bytes per voxel | 8 | 8 | 8 | 4 |
| Kernel, MaiCity / college | 21 / 21 | 21 / 21 | 5 / 25 | 5 / 7 |
| Direction bins | 40 x 40 | 40 x 40 | 360 x 360 | 60 x 60 |
| Hits to be occupied, MaiCity / college | not given | 50 / 50 | 1 / 80 | 1 / 50 |

## Steps

1. Read the paper (arXiv 2509.20081; the tables also from the page image) and chose Tables I and II, the DB-TSDF rows.
2. **Pass criterion, written into `docker/demo/evaluate.py` before the first mapping run and not changed since:**
   MaiCity C-L1 <= 4.1 cm, Recall >= 90.6 %, F-score >= 93.6 %; Newer College C-L1 <= 11.9 cm, Recall >= 89.4 %,
   F-score >= 88.3 % (the paper's values with a margin of 1 or 2 cm and 3 points), and no scan lost.
3. Built the upstream Dockerfile unchanged: works, 5.4 min. `rosdep` reports an unknown key `PCL`, which is harmless.
4. Added `docker/Dockerfile.demo` on top of it, with the evaluator at a fixed commit and the two other branches. Those
   branches also need `libceres-dev` and `libann-dev` (`Could not find a package configuration file provided by "Ceres"`).
5. Data: MaiCity 01 from the official archive (as `scripts/download_test.sh` does), ground truth and the Newer College
   quad subset from the links in SHINE-Mapping's scripts. The paper does not name the MaiCity sequence; 01 is the one in
   the README and in SHINE-Mapping's configuration, and it uses the 64-beam scanner that the paper describes.
6. Checked the evaluator on SHINE-Mapping's published meshes (table below).
7. First run on MaiCity with `mai.yaml`: FAIL, and one of 100 scans was missing. The demo now starts the bag paused and
   then resumes it, which gave 100 of 100 every time, with the same scores. The loss could not be
   repeated: with the README's `ros2 bag play`, all 100 scans arrived in 4 of 4 runs, and in 12 more starts at 0.2 times
   real time the first scan was always mapped. So starting paused is only a precaution.
8. Checked the frames: the bag's scans with the bag's poses lie on the ground truth (median distance 1 cm), so the
   poor score is not an alignment error. ICP alignment of the mesh does not help either (F 27.3 % with the ground truth
   also cropped to the mapped area).
9. Ran the two other branches with their own parameters, then a wider grid, because the MaiCity presets end at x = 100 m
   while the ground truth reaches x = 131.9 m.
10. Two `legacy` attempts on Newer College stopped, at scan 1 and at scan 277, because the node gave no output for a scan.
    The likely cause is my scan player: the node silently discards a scan that it handles before its pose. Sending the
    poses five scans ahead cured it.
11. Scored the node's exported surface voxels and meshed them again without smoothing, to separate map from mesh.

## Result

Evaluator check, SHINE-Mapping's published meshes (`shine_reproduce_icra23.zip`) against the SHINE-Mapping rows of
Tables I and II:

| | Acc (cm) | Comp (cm) | C-L1 (cm) | Recall (%) | F-score (%) |
| --- | --- | --- | --- | --- | --- |
| MaiCity, measured | 2.9 | 3.2 | 3.0 | 95.0 | 95.3 |
| MaiCity, Table I | 1.1 | 3.2 | 2.9 | 95.2 | 95.9 |
| Newer College, measured | 6.5 | 9.5 | 8.0 | 94.0 | 94.0 |
| Newer College, Table II | 6.7 | 10.0 | 8.4 | 93.6 | 93.7 |

Only Acc on MaiCity differs. SHINE-Mapping's README says that its accuracy uses a ground truth masked by all compared
methods, which is not published.

MaiCity 01 (threshold 10 cm), exported mesh, all complete runs:

| Run | Scans | Acc | Comp | C-L1 | Recall | F-score |
| --- | --- | --- | --- | --- | --- | --- |
| **Paper, Table I** | | **1.7** | **4.6** | **3.1** | **93.6** | **96.6** |
| default branch, `mai.yaml`, run 1 | 99/100 | 12.6 | 29.7 | 21.1 | 16.0 | 18.0 |
| default branch, `mai.yaml`, run 2 | 100/100 | 12.6 | 29.7 | 21.1 | 15.9 | 17.9 |
| default branch, `mai.yaml`, run 3 (final image) | 100/100 | 12.6 | 29.7 | 21.1 | 15.9 | 17.9 |
| default branch, grid to x = 140 m | 100/100 | 12.5 | 13.1 | 12.8 | 19.5 | 20.7 |
| `db_tsdf_32`, its `mai.yaml` | 100/100 | 12.6 | 29.6 | 21.1 | 16.2 | 18.1 |
| `legacy`, its launch parameters | 100/100 | 3.2 | 98.8 | 51.0 | 16.1 | 27.7 |
| `legacy`, grid x = -40 to 140 m | 100/100 | 3.2 | 87.1 | 45.2 | 17.5 | 29.8 |
| `legacy`, 5 hits (value of the first commit, f527dd2) | 100/100 | 3.1 | 98.5 | 50.8 | 16.2 | 27.9 |
| `legacy`, 5 hits, grid x = -40 to 140 m | 100/100 | 3.2 | 86.3 | 44.8 | 17.8 | 30.2 |

Newer College quad, 1300 scans (threshold 20 cm), exported mesh:

| Run | Scans | Acc | Comp | C-L1 | Recall | F-score |
| --- | --- | --- | --- | --- | --- | --- |
| **Paper, Table II** | about 2000 | **9.1** | **10.7** | **9.9** | **92.4** | **91.3** |
| default branch, `college.yaml`, run 1 | 1300/1300 | 19.5 | 21.5 | 20.5 | 73.0 | 61.2 |
| default branch, `college.yaml`, run 2 (final image) | 1300/1300 | 19.5 | 21.5 | 20.5 | 73.0 | 61.2 |
| `legacy`, its launch parameters | 1300/1300 | 11.0 | 14.1 | 12.5 | 92.2 | 89.0 |
| Paper, Section IV-B, input downsampled by 2 | | 11.4 | 13.1 | 12.3 | 92.7 | 87.4 |

The meshes of the default branch are byte-identical between complete runs on the same input (MaiCity runs 2 and 3, Newer College
runs 1 and 2, by SHA-256), which supports the paper's claim that the method is deterministic.

After the fact, the same metric on the map instead of the exported mesh. "Points" are the voxels that
`/save_grid_ply` writes; "no smoothing" is Marching Cubes on those voxels without the Gaussian filter:

| Map | Acc | Comp | C-L1 | Recall | F-score |
| --- | --- | --- | --- | --- | --- |
| MaiCity, default branch run 2, points | 4.1 | 20.9 | 12.5 | 86.8 | 92.9 |
| MaiCity, `legacy` wide grid, points | 2.6 | 13.0 | 7.8 | 89.1 | 94.2 |
| MaiCity, `legacy` wide grid, no smoothing | 3.2 | 11.7 | 7.5 | 89.4 | 94.4 |
| **MaiCity, `legacy` 5 hits, wide grid, no smoothing** | 3.3 | 2.8 | 3.1 | 96.5 | 98.2 |
| Newer College, `legacy`, points | 9.1 | 7.3 | 8.2 | 95.6 | 92.7 |
| Newer College, `legacy`, no smoothing | 12.8 | 10.1 | 11.4 | 95.5 | 86.6 |

So the `legacy` map reaches the level of Table I (C-L1 3.1 cm in both) once the hit threshold is 5, the grid covers the
ground truth and the smoothing is left out. On Newer College, where noise makes the surfaces thicker, the smoothing
raises the F-score instead (86.6 % without it, 89.0 % with it).

Why the exported meshes score low:

- **Default branch: the mesh is a slab.** `exportMesh` marks every occupied voxel as inside (`grid_16.hpp:489-502`; the test for
  surface voxels, `is_surface`, is computed at line 492 and never used). With `occ_min_hits: 1` each hit makes the half
  cube behind it occupied. On two road patches the mesh has two sheets, at about z = -1.84 m and z = -1.59 m, and the
  road is at about -1.73 m. The median distance from the mesh to the ground truth is 13.4 cm, above the 10 cm threshold.
- **`legacy`: thin surfaces vanish.** `vtk_mesh_extractor.cpp` marks only the hit voxels as inside, then smooths with a
  standard deviation of 1. VTK uses three weights here, 0.27, 0.45 and 0.27. In a layer one voxel thick the inside voxel keeps a
  weight of 0.45, less than one half, so its value turns positive and Marching Cubes finds no surface. One road patch
  has no triangles at all, and a synthetic flat layer one voxel thick gives 0 triangles with the same VTK filters
  (two voxels thick: 1444).

The remaining C-L1 gap of `legacy` on Newer College does not come from the grid, which stops short of the ground truth in
x: with the ground truth cropped to the mapped area it is still 12.3 cm. Shifting the mesh by half a voxel leaves it at
12.5 cm. The subset has fewer scans than the paper used; whether that explains the gap was not tested.

How the paper's meshes were made is an open question: did the authors use other smoothing or parameters? Comments in the
first commit (f527dd2) mention `0.05 for college` and `1.5 for college`, so the settings changed by dataset.

Demo output (default branch, which the demo calls `VARIANT=main`; MaiCity, run 2):

```
[demo] === mai (variant main) ===
[demo] scans integrated: 100 of 100
[demo] time per scan: mean 39.7 ms, median 39.2 ms, max 70.0 ms (indicative, shared CPU)
[demo] mesh: 385191184 bytes, sha256 2d838f9b9913f692
[eval]          DB-TSDF       12.6   29.7   21.1    15.9     17.9
[eval]          paper          1.7    4.6    3.1    93.6     96.6
[eval] precision 20.5 %
[eval] MISS C-L1 <= 4.1
[eval] MISS Recall >= 90.6
[eval] MISS F-score >= 93.6
[demo] mai: FAIL
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/robotics-upo__DB-TSDF.git
cd robotics-upo__DB-TSDF
docker build -t db_tsdf_ros2:humble --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) .
docker build -f docker/Dockerfile.demo -t db_tsdf_demo .
docker run --rm -v <data>:/data db_tsdf_demo fetch_data.sh mai college      # 4.4 GB download
docker run --rm -v <data>:/data db_tsdf_demo                       # MaiCity, then Newer College
docker run --rm -e VARIANT=legacy -v <data>:/data db_tsdf_demo run_demo.sh mai
docker run --rm -e CONFIG=tdfGridSizeX_high:=140.0 -v <data>:/data db_tsdf_demo run_demo.sh mai
```

`<data>` must be writable by the container user. No GPU is needed. `VARIANT` selects the code version: `main` (the default
branch, `db_tsdf_16`), `paper32` (`db_tsdf_32`) or `legacy`.

## Limitations / notes

- All containers ran on three CPU cores and builds with at most three jobs, on a host shared with other replications. Times
  are only indicative: about 35 ms per scan for the default branch on Newer College (7x7x7 kernel) and 1.36 s for `legacy`
  (21x21x21 kernel). The paper reports 154.8 ms for the 21x21x21 kernel at 0.05 m on 16 threads. The claim that the time
  does not depend on the voxel size (Fig. 7) was not tested.
- The quad subset has 1300 scans (frames 500 to 1799 of the long sequence); the paper says about 2000. It carries
  SHINE-Mapping's refined poses.
- MaiCity was played at 0.2 times real time; `player.py` waits for the node after each scan, so nothing is lost.
- `legacy` picks the kernel from the direction seen from the world origin, not from the sensor (upstream issue 1). The
  other two branches have the authors' fix (56a91d4 on the default branch).
- `mapper_launch.py` always opens RViz, so the demo starts the node directly with the same preset files.
- The build uses `-march=native`; an image may not run on an older CPU.
- The re-meshing and point scores were made with scratch scripts (a vectorised copy of the metric that gives the same
  values as SHINE-Mapping's code on the first MaiCity mesh); they are not part of the demo.

## Reviewer note (2026-12-22)

- Naming: the repository has no branch called `main`. In the demo, `VARIANT=main` means the default branch (`db_tsdf_16`, 663c5a8).
- Checked against the console logs: the scores of all complete runs agree with the tables, and SHINE-Mapping's published mesh passes the same evaluator with its own numbers, except Acc on MaiCity, as explained above. In `grid_16.hpp`, `is_surface` is computed at line 492 and not used, and the smoothing before Marching Cubes is applied as described.
- The result stays `partial`: the default branch is far from Tables I and II, and the `legacy` branch, which matches the paper's description, misses the pre-set C-L1 limit on Newer College by 0.6 cm and fails on MaiCity. The scores without smoothing (F-score 98.2 %) were computed after the runs with our own scripts; they suggest that the map is good and the export is not, but they are not the authors' pipeline.
