# CLAUDE.md

## What this is

Dataflow ORB-SLAM2 (Stefano Aldegheri, Nicola Bombieri, Daniele D. Bloisi, Alessandro Farinelli,
"Data Flow ORB-SLAM for Real-time Performance on Embedded GPU Boards", IROS 2019). A fork of
ORB-SLAM2 (Raul Mur-Artal) in which the ORB feature extraction of the tracking thread is
rewritten as a data-flow graph (OpenVX-style nodes: image pyramid, Gaussian blur, FAST, grid,
quadtree distribution, orientation, ORB descriptors) whose heavy nodes run as CUDA kernels on the
GPU, optionally pipelined with the rest of tracking. Target platform: NVIDIA Jetson TX2
(JetPack 4.2.2); it also builds on desktop CUDA GPUs. Only the monocular KITTI example is
supported (`Examples/Monocular/mono_kitti.cc`).

## Build

Dependencies: CUDA, OpenCV 3.4.x **with the CUDA contrib modules** (cudafilters, cudawarping,
cudaarithm, cudev), Pangolin (<= v0.6 for C++11), Eigen 3, the bundled `Thirdparty/DBoW2` and
`Thirdparty/g2o`.

```
(cd Thirdparty/DBoW2 && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make)
(cd Thirdparty/g2o   && mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make)
tar -xzf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary
mkdir build && cd build && cmake .. -DUSE_CUSTOM_VX=ON -DUSE_CUSTOM_VX_GPU=ON && make
```

CMake options (CMakeLists.txt): `USE_CUSTOM_VX` (data-flow extraction instead of the original
ORBextractor), `USE_CUSTOM_VX_GPU` (run its nodes on the GPU, else CPU), `USE_PIPELINE` (pipelined
feature extraction), `WAIT_PIPELINE`, `SYNC_TYPE` (0/1/2, tracking-local mapping sync).
The library goes to `libs/<_custom><_gpu|_cpu><_pipeline><_wait>_<sync>/libORB_SLAM2.so`, the
executable to `build/mono_kitti`. `build_all.sh` builds all 27 option combinations used in the paper.
`CUDA` is always required (`cuda_add_library`), even for the "standard ORB-SLAM2" configuration.

## Run

```
./build/mono_kitti Vocabulary/ORBvoc.txt Examples/Monocular/KITTI04-12.yaml <seq_dir> \
    [fps_multiplier] [frames_to_skip] [""|skip|skip_noimgtime] [""|no] [init_slowdown] [start] [end]
```

`<seq_dir>` has the KITTI odometry layout (`image_0/NNNNNN.png`, `times.txt`). By default it
simulates a real-time camera (waits for the next frame's timestamp). The YAML must contain
`Camera.width`/`Camera.height` matching the images (only `KITTI04-12.yaml`, 1226x370, is set).
The Pangolin viewer is always enabled (needs an X display). Outputs in the working directory:
`trajectory.tum`, `trajectory_lost.tum`, `kf_trajectory.tum`, `trajectory.kitti`, and `times.txt`
(per-frame: init, lost, tracking time, keyframe flags).

## Architecture

- `src/`, `include/`: ORB-SLAM2 (System, Tracking, LocalMapping, LoopClosing, Frame, ORBextractor, ...),
  modified so `Frame`/`ORBextractor`/`Tracking` use the data-flow extractor under
  `#ifdef CUSTOM_VX` / `CUSTOM_VX_GPU`.
- `custom_openvx/`: the data-flow ORB extraction. `functions.cpp` builds the node graph;
  `scale.cu`, `gaussian.cu`, `fast.cu` are CUDA kernels (with OpenCV CUDA helpers);
  `compute_grid.cc`, `compute_quadtree.cc`, `compute_angle.cc`, `compute_orb.cc` are CPU nodes;
  `schedule.*.i.cc` are the generated schedules for the different mappings.
- `Examples/ROS/ORB_SLAM2`: ROS 1 nodes (not built by default).
- `Dockerfile`: upstream (CUDA 10.2 + ROS Melodic); currently unbuildable (see below).

## Docker (replication)

`docker/Dockerfile.demo` (Ubuntu 18.04, CUDA 11.1.1, OpenCV 3.4.16 + contrib CUDA modules,
Pangolin v0.6; no ROS) builds `mono_kitti` with the GPU data-flow extraction. The demo runs it on
KITTI odometry sequence 04 (= raw drive 2011_09_30_drive_0016, frames 0-270), prepared by
`docker/fetch_kitti_raw.sh <data>` (1.1 GB download), inside Xvfb, then
`docker/evaluate_ate.py` aligns the trajectory to OXTS GPS positions (Sim(3)) and prints the ATE.

```
docker build -f docker/Dockerfile.demo --build-arg JOBS=3 --build-arg CUDA_ARCH_BIN=8.6 \
    -t osrr/xaldyz__dataflow-orbslam:demo .
docker/fetch_kitti_raw.sh <data>
docker run --rm --gpus all --name osrr_dfslam -v <data>/seq04:/data:ro osrr/xaldyz__dataflow-orbslam:demo
```

Prints `[demo] RESULT: PASS|FAIL`. Set `CUDA_ARCH_BIN` to the GPU's compute capability
(e.g. 7.5, 8.6, 8.9). Environment: `DEMO_END_FRAME`, `DEMO_ATE_MAX`, `DEMO_MIN_TRACKED`, `DEMO_OUT`.
