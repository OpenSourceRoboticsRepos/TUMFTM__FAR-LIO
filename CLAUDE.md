# CLAUDE.md

Guidance for working with this repository.

## What this is

FAR-LIO (IROS 2026, arXiv 2606.26010): CUDA-accelerated LiDAR-inertial odometry from TUM FTM. Two ROS 2 Jazzy nodes in
C++20/CUDA, configured by one file, `config/far-lio.yml`:

- `LidarOdometry` (`ros_packages/tam_odometry`, executable `tam_cuda_gicp_ext`): undistortion, voxel downsampling,
  sparsity-aware GICP against a voxel hash map on the GPU. Takes its initial guess from `/tf`.
- `StateEstimation` (`ros_packages/tam_state_estimation_node`, executable `tam_state_estimation_node_ekf_3d_nh`): 100 Hz
  3D EKF with delay compensation; fuses the registered poses and the raw IMU, publishes `/core/state/odometry` and `/tf`.

## Layout

- `lib_cpp/odometry_cpp`: ROS-free library. `base/` types and interfaces, `modules/` one folder per pipeline module
  (CPU `.hpp`, GPU `.cuh`), `odometry_pipeline/` ties them together (compile-time configuration by templates).
- `lib_cpp/state_estimation_cpp`: ROS-free EKF, outlier rejection, state machine.
- `submodules/TAM__common`: messages, watchdogs, parameter and debug-signal (tsl) libraries. Needs
  `git submodule update --init --recursive`.
- `docs/`: documentation site. `docs/usage.md` links the sample bag (KITTI odometry 04).

## Build and run (upstream)

- `docker build -f docker/Dockerfile --build-arg CUDA_ARCHITECTURES=<86|89|120> -t ghcr.io/tumftm/far-lio:latest .`
  The published image contains kernels for 89 and 120 only; an RTX 30xx needs its own build with 86.
- `./run.sh <bag>` starts both nodes and a bag player with docker compose on the host network.
- CPU nodes (`tam_gicp_ext`, `tam_icp_ext`, `tam_icp_cv`) are built too; `-DBUILD_CUDA=OFF` builds only those.

## Headless demo (replication files)

- `docker/Dockerfile.demo`: thin layer on the upstream image; usage in its header.
- `docker/demo/run_demo.sh`: starts both nodes with the released configuration, replays the bag, records, evaluates.
- `docker/demo/evaluate.py`: APE and RPE with evo against `/ground_truth`, next to Table II of the paper; run times from
  the debug topic.
- `docker/demo/kitti_to_bag.py`: makes the same kind of bag from other KITTI sequences.
- `docker/demo/fastdds_shm.xml`: DDS over shared memory; the 2 MB clouds get lost over UDP with default host buffers.
