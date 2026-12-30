.. _wrappers_3rd_party:

======================
3rd-party wrappers
======================
For the sake of scientific comparison between different methods, we provide wrappers of
other LiDAR and LiDAR-inertial odometry methods that mimic the interface of
:ref:`mola-lidar-odometry-cli <mola_lidar_odometry_cli>`,
so exactly the same input datasets can be processed by different methods.

.. list-table::
   :widths: 13 13 27 27 20
   :header-rows: 1

   * - Method
     - Sensors
     - Repository
     - Offline program
     - License: wrapper / method
   * - `KISS-ICP`_
     - LiDAR
     - `mola_kiss_icp_wrapper <https://github.com/MOLAorg/mola_kiss_icp_wrapper>`__
     - ``mola-lidar-odometry-cli-kiss``
     - MIT / MIT
   * - `SiMpLE`_
     - LiDAR
     - `mola_simple_wrapper <https://github.com/MOLAorg/mola_simple_wrapper>`__
     - ``mola-lidar-odometry-cli-simple``
     - MIT / MIT
   * - `Traj-LO`_
     - LiDAR
     - `mola_traj_lo_wrapper <https://github.com/MOLAorg/mola_traj_lo_wrapper>`__
     - ``mola-traj-lo-cli``
     - GPL-3.0 / MIT
   * - `FAST-LIO2`_
     - LiDAR + IMU
     - `mola_fast_lio2_wrapper <https://github.com/MOLAorg/mola_fast_lio2_wrapper>`__
     - ``mola-fast-lio2-cli``
     - GPL-2.0 / GPL-2.0
   * - `iG-LIO`_
     - LiDAR + IMU
     - `mola_ig_lio_wrapper <https://github.com/MOLAorg/mola_ig_lio_wrapper>`__
     - ``mola-ig-lio-cli``
     - GPL-2.0 / GPL-2.0
   * - `DLIO`_
     - LiDAR + IMU
     - `mola_dlio_wrapper <https://github.com/MOLAorg/mola_dlio_wrapper>`__
     - ``mola-dlio-cli``
     - GPL-3.0 / MIT
   * - `GLIM`_
     - LiDAR + IMU
     - `mola_glim_wrapper <https://github.com/MOLAorg/mola_glim_wrapper>`__
     - ``mola-glim-cli``
     - BSD-3-Clause / MIT
   * - `Ellipse-LIO`_
     - LiDAR + IMU
     - `mola_ellipse_lio_wrapper <https://github.com/MOLAorg/mola_ellipse_lio_wrapper>`__
     - ``mola-ellipse-lio-cli``
     - GPL-3.0 / MIT
   * - `CIO-LIO`_
     - LiDAR + IMU
     - `mola_cio_lio_wrapper <https://github.com/MOLAorg/mola_cio_lio_wrapper>`__
     - ``mola-cio-lio-cli``
     - GPL-3.0 / Apache-2.0
   * - `RKO-LIO`_
     - LiDAR + IMU
     - `mola_rko_lio_wrapper <https://github.com/MOLAorg/mola_rko_lio_wrapper>`__
     - ``mola-rko-lio-cli``
     - GPL-3.0 / MIT
   * - `BIEVR-LIO`_
     - LiDAR + IMU
     - `mola_bievr_lio_wrapper <https://github.com/MOLAorg/mola_bievr_lio_wrapper>`__
     - ``mola-bievr-lio-cli``
     - GPL-3.0 / BSD-3-Clause

They are not in the ROS distributions: build them from sources, as explained below for each one.
The licenses above are those of the sources. The core modules of MOLA are under the GPL-3.0, and so
is, as a whole, a program that links them.

To compare methods, keep in mind that:

- The offline programs process every scan, whatever the speed of the computer. Some of the online
  modules for ``mola-cli`` drop scans if the computer cannot keep up: see :ref:`gui_vs_cli`.
- Each pipeline YAML has the sensor calibration of one dataset, and the parameters of the method for it.
  For bags without ``/tf``, the programs read the same variables for the sensor poses as
  MOLA-LO (``MOLA_USE_FIXED_LIDAR_POSE``, ``LIDAR_POSE_X``, etc.).
- The KITTI odometry benchmark has no IMU: LiDAR-inertial methods get a synthetic, stationary
  one, so its results do not show what they can do.
- Each method stamps its poses in its own way (at the start, in the middle or at the end of the
  sweep), which matters for relative metrics. See the README of each repository.

____________________________________________

|

KISS-ICP
--------------------------------------
Wrapper for the work :cite:`vizzo2023kiss`.

Repository: https://github.com/MOLAorg/mola_kiss_icp_wrapper

It builds KISS-ICP v1.3.0 and reads all the dataset sources of MOLA-LO: rawlogs, ROS 1
and ROS 2 bags, KITTI, KITTI-360, MulRan and Paris-Luco. Each ``--input-*`` option is
there only if its ``mola_input_*`` package was found at build time.

.. dropdown:: Compile instructions
   :icon: code-square

   Clone in your ROS 2 workspace:

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_kiss_icp_wrapper.git --recursive

   Install dependencies:

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y

   Compile:

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      colcon  build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

.. dropdown:: CLI reference
   :icon: checklist

   .. code-block:: text

      Usage: mola-lidar-odometry-cli-kiss [OPTIONS]

      Options:
        -h,--help                   Print this help message and exit
        --min-range FLOAT [0]       Minimum point range [m]
        --max-range FLOAT [100]     Maximum point range [m]
        --voxel-size FLOAT:POSITIVE Map voxel size [m] (default: max-range / 100)
        --max-points-per-voxel INT:POSITIVE [20]
                                    Map points kept per voxel
        --initial-threshold FLOAT [2]
                                    Initial correspondence threshold [m] of the adaptive threshold
        --min-motion-th FLOAT [0.1]
                                    Minimum motion [m] to update the adaptive threshold
        --max-num-iterations INT:POSITIVE [500]
                                    Maximum number of ICP iterations per scan
        --convergence-criterion FLOAT [0.0001]
                                    ICP stops when the norm of the pose increment is below this
        --num-threads INT [0]       Maximum number of threads (0: all the cores this process may
                                    run on). 1 gives repeatable results
        --output-tum-path TEXT      Save the estimated path as a TXT file using the TUM file
                                    format (see evo docs)
        --no-deskew                 Skip scan de-skew
        --only-first-n INT          Run for the first N steps only (0=default, not used)
        --input-rawlog TEXT         INPUT DATASET: rawlog. Input dataset in rawlog format
                                    (*.rawlog)
        --input-rosbag2 TEXT        INPUT DATASET: rosbag2. Input dataset in rosbag2 format
                                    (*.mcap)
        --input-rosbag1 TEXT        INPUT DATASET: rosbag1. Input dataset in ROS 1 bag format
                                    (*.bag). Accepts several comma-separated files, replayed as
                                    one chronological sequence
        --lidar-sensor-label TEXT   If provided, this supersedes the values in the
                                    'lidar_sensor_labels' entry of the odometry pipeline, defining
                                    the sensorLabel/topic name to read LIDAR data from. It can be
                                    a regular expression (std::regex)
        --input-kitti-seq TEXT      INPUT DATASET: Use KITTI dataset sequence number 00|01|...
        --kitti-correction-angle-deg FLOAT
                                    Correction vertical angle offset (see Deschaud,2018)
        --input-kitti360-seq TEXT   INPUT DATASET: Use KITTI360 dataset sequence number 00|01|...
        --input-mulran-seq TEXT     INPUT DATASET: Use Mulran dataset sequence KAIST01|KAIST01|...
        --input-paris-luco          INPUT DATASET: Use Paris Luco dataset (unique sequence=00)

.. dropdown:: Example: run on a KITTI sequence
   :icon: terminal

   .. code-block:: bash

      KITTI_BASE_DIR=/path/to/kitti mola-lidar-odometry-cli-kiss \
        --input-kitti-seq 04 \
        --output-tum-path kiss_kitti04.tum

   Add ``--num-threads 1`` for repeatable results.

|


SiMpLE
--------------------------------------
Wrapper for the work :cite:`bhandari2024minimal`.

Repository: https://github.com/MOLAorg/mola_simple_wrapper

It reads rawlogs, ROS 2 bags, KITTI, KITTI-360, MulRan and Paris-Luco. The parameters of
the method are in a YAML file, which is mandatory: the repository has those of the authors
in `upstream/configs <https://github.com/MOLAorg/mola_simple_wrapper/tree/main/upstream/configs>`_.

.. dropdown:: Compile instructions
   :icon: code-square

   Clone in your ROS 2 workspace:

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_simple_wrapper.git --recursive

   Install dependencies:

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y

   Compile:

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      colcon  build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

.. dropdown:: CLI reference
   :icon: checklist

   .. code-block:: text

      Usage: mola-lidar-odometry-cli-simple [OPTIONS]

      Options:
        -h,--help                   Print this help message and exit
        -c,--config-file TEXT REQUIRED
                                    Simple config file
        --output-tum-path TEXT      Save the estimated path as a TXT file using the TUM file
                                    format (see evo docs)
        --only-first-n INT          Run for the first N steps only (0=default, not used)
        --input-rawlog TEXT         INPUT DATASET: rawlog. Input dataset in rawlog format
                                    (*.rawlog)
        --input-rosbag2 TEXT        INPUT DATASET: rosbag2. Input dataset in rosbag2 format
                                    (*.mcap)
        --lidar-sensor-label TEXT   If provided, this supersedes the values in the
                                    'lidar_sensor_labels' entry of the odometry pipeline, defining
                                    the sensorLabel/topic name to read LIDAR data from. It can be
                                    a regular expression (std::regex)
        --input-kitti-seq TEXT      INPUT DATASET: Use KITTI dataset sequence number 00|01|...
        --kitti-correction-angle-deg FLOAT
                                    Correction vertical angle offset (see Deschaud,2018)
        --input-kitti360-seq TEXT   INPUT DATASET: Use KITTI360 dataset sequence number 00|01|...
        --input-mulran-seq TEXT     INPUT DATASET: Use Mulran dataset sequence KAIST01|KAIST01|...
        --input-paris-luco          INPUT DATASET: Use Paris Luco dataset (unique sequence=00)

.. dropdown:: Example: run on a KITTI sequence
   :icon: terminal

   .. code-block:: bash

      KITTI_BASE_DIR=/path/to/kitti mola-lidar-odometry-cli-simple \
        -c ~/ros2_mola_ws/src/mola_simple_wrapper/upstream/configs/config_KITTI_offline.yaml \
        --input-kitti-seq 04 \
        --output-tum-path simple_kitti04.tum

|


Traj-LO
--------------------------------------
Wrapper for the work :cite:`zheng2024trajlo`.

Repository: https://github.com/MOLAorg/mola_traj_lo_wrapper

Traj-LO is a continuous-time method: each sweep is cut into short segments (40 ms by
default), and the poses at their ends are estimated together over a sliding window. Its
output therefore has more poses than the dataset has scans. It uses no IMU at all.

It provides:

- ``mola::TrajLoOdometry``, an online module loadable from a ``mola-cli`` launch
  YAML. For Oxford Spires, ``mola-trajlo-gui-oxford-spires <sequence>`` launches it.
- ``mola-traj-lo-cli``, an offline, loss-free CLI over KITTI, ROS 1 bags, ROS 2 bags,
  MulRan and rawlogs. Two runs on the same data give identical results.
- Pipeline YAMLs for KITTI, Oxford Spires and GrandTour.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_traj_lo_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_traj_lo_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
      source install/setup.bash

.. dropdown:: Example: run on a KITTI sequence
   :icon: terminal

   .. code-block:: bash

      KITTI_BASE_DIR=/path/to/kitti mola-traj-lo-cli \
        -c $(ros2 pkg prefix mola_traj_lo_wrapper)/share/mola_traj_lo_wrapper/pipelines/trajlo-kitti.yaml \
        --input-kitti-seq 04 \
        --output-tum-path trajlo_kitti04.tum

|


FAST-LIO2
--------------------------------------
Wrapper for the work :cite:`xu2022fastlio2`.

Repository: https://github.com/MOLAorg/mola_fast_lio2_wrapper

FAST-LIO2 is an iterated extended Kalman filter that registers the raw points of each scan
against an incremental k-d tree (ikd-Tree).

Its license, GPL-2.0-only, cannot be combined with that of MOLA, GPL-3.0, in one program.
The repository therefore builds two programs, which only exchange data through a rawlog,
in a file or in a pipe:

- ``mola-fast-lio2-cli`` (GPL-2.0-only) runs FAST-LIO2 on an MRPT rawlog, without dropping
  any scan. It has no MOLA code. ``--synthetic-imu`` feeds a stationary IMU to run LiDAR-only
  datasets.
- ``mola-fast-lio2-dataset2rawlog`` (GPL-3.0-only) writes a dataset that MOLA reads (MulRan,
  KITTI, ROS 1 and ROS 2 bags) as a rawlog.

There is no online module for ``mola-cli``. There are pipeline YAMLs for KITTI and for most of
the :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_fast_lio2_wrapper.git --recursive

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_fast_lio2_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash

.. dropdown:: Example: run on a MulRan sequence
   :icon: terminal

   .. code-block:: bash

      MULRAN_BASE_DIR=/path/to/MulRan \
        mola-fast-lio2-dataset2rawlog --input-mulran-seq KAIST01 -o - | \
        mola-fast-lio2-cli \
          -c $(ros2 pkg prefix mola_fast_lio2_wrapper)/share/mola_fast_lio2_wrapper/pipelines/fastlio2-mulran.yaml \
          --input-rawlog - \
          --output-tum-path fastlio2_kaist01.tum

|


iG-LIO
--------------------------------------
Wrapper for the work :cite:`chen2024iglio`.

Repository: https://github.com/MOLAorg/mola_ig_lio_wrapper

iG-LIO is a tightly-coupled LiDAR-inertial odometry: the GICP constraints of each scan against
an incremental voxel map and those of the IMU are solved together.

Like FAST-LIO2, it is GPL-2.0-only, so ``mola-ig-lio-cli`` has no MOLA code and reads
MRPT rawlogs only. The rawlogs come from ``mola-fast-lio2-dataset2rawlog``, the converter of
the FAST-LIO2 wrapper above, through a file or a pipe: build that package too. There is no
online module for ``mola-cli``. There are pipeline YAMLs for KITTI and for most of the
:ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_ig_lio_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_ig_lio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash

.. dropdown:: Example: run on a Newer College sequence
   :icon: terminal

   .. code-block:: bash

      # The bags of a sequence, in order:
      mola-fast-lio2-dataset2rawlog \
        --input-rosbag1 /path/to/part0.bag,/path/to/part1.bag \
        --lidar-topic /os1_cloud_node/points --imu-topic /os1_cloud_node/imu -o - | \
        mola-ig-lio-cli \
          -c $(ros2 pkg prefix mola_ig_lio_wrapper)/share/mola_ig_lio_wrapper/pipelines/iglio-newer-college.yaml \
          --input-rawlog - \
          --output-tum-path iglio.tum

|


DLIO
--------------------------------------
Wrapper for the work :cite:`chen2023dlio`.

Repository: https://github.com/MOLAorg/mola_dlio_wrapper

Unlike filter-based methods such as FAST-LIO2, DLIO uses no filter and no factor
graph: the pose comes from GICP scan-to-submap registration, and the IMU is
fused by a nonlinear geometric observer with constant gains. Every point is
deskewed against a continuous IMU-integrated trajectory rather than a
per-scan linear interpolation, and the local map is a submap selected from
keyframes by a hull plus kNN search rather than a voxel or octree structure.

It provides two entry points:

- ``mola::DlioOdometry``, an online module loadable from a ``mola-cli`` launch
  YAML (``type: mola::DlioOdometry``), which publishes localization and submap
  updates so the MOLA GUI draws the trajectory and the growing map live. Built
  against MOLA 3.9.0 or newer, it also works with ``mola-cli --offline-replay``
  (see :ref:`mola_cli_offline_replay`), which waits for each scan instead of
  dropping it. For Oxford Spires, ``mola-dlio-gui-oxford-spires <sequence>`` launches it.
- ``mola-dlio-cli``, an offline tool that waits for each observation to finish
  before feeding the next, so no scan is ever dropped. This is the one to use
  for comparisons: see :ref:`gui_vs_cli`.

Its input can be a ROS 1 or ROS 2 bag, a rawlog, MulRan, or KITTI (with a synthetic, stationary
IMU). There are pipeline YAMLs for KITTI and for most of the
:ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   Clone in your ROS 2 workspace:

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_dlio_wrapper.git --recursive

   Install dependencies and compile:

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_dlio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
      source install/setup.bash

|


GLIM
--------------------------------------
Wrapper for the work :cite:`koide2024glim`.

Repository: https://github.com/MOLAorg/mola_glim_wrapper

Upstream GLIM is a full SLAM system: an odometry front end, a sub-mapping
stage, and a global-mapping back end with loop closure. **This wrapper
instantiates the odometry stage only** (``glim::OdometryEstimationCPU``, a
fixed-lag factor-graph estimator over GICP/VGICP scan-to-model factors and
preintegrated IMU factors).

That is deliberate. The wrapper exists for cross-method *odometry*
comparison, and a loop-closed, globally optimized trajectory is not
comparable with the odometry-only results the other wrappers on this page
produce.

It provides:

- ``mola::GlimOdometry``, an online module loadable from a ``mola-cli`` launch
  YAML. For Oxford Spires, ``mola-glim-gui-oxford-spires <sequence>`` launches it.
- ``mola-glim-cli``, an offline, loss-free CLI over the MOLA dataset sources:
  KITTI, ROS 1 bags, ROS 2 bags, MulRan and rawlog.
- Pipeline YAMLs for KITTI and for most of the
  :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   Everything GLIM needs is vendored in the repository, so the only
   prerequisites are system packages: GTSAM >= 4.2 with ``gtsam_unstable``
   (``ros-$ROS_DISTRO-gtsam`` on ROS distributions), Eigen 3, Boost (graph,
   filesystem, serialization), spdlog, OpenMP, plus MRPT and the MOLA core
   packages.

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_glim_wrapper.git --recursive

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_glim_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
      source install/setup.bash

.. dropdown:: Example: run on a KITTI sequence
   :icon: terminal

   .. code-block:: bash

      KITTI_BASE_DIR=/path/to/kitti mola-glim-cli \
        -c $(ros2 pkg prefix mola_glim_wrapper)/share/mola_glim_wrapper/pipelines/glim-kitti.yaml \
        --input-kitti-seq 04 \
        --output-tum-path /tmp/glim_kitti04.tum

|


Ellipse-LIO
--------------------------------------
Wrapper for the work :cite:`border2026ellipselio`.

Repository: https://github.com/MOLAorg/mola_ellipse_lio_wrapper

EllipseLIO is an iterated extended Kalman filter LIO whose map is made of
ellipsoids built by tensor voting: each scan is registered with a
point-to-ellipsoid model, and the input filtering adapts to the range. The
wrapper runs the upstream algorithm with its ROS dependencies removed, and
without the camera colorization.

It provides:

- ``mola::EllipseLioOdometry``, an online module loadable from a ``mola-cli``
  launch YAML. Built against MOLA 3.9.0 or newer, it also works with
  ``mola-cli --offline-replay`` (see :ref:`mola_cli_offline_replay`).
  For Oxford Spires, ``mola-ellipselio-gui-oxford-spires <sequence>`` launches it.
- ``mola-ellipse-lio-cli``, an offline, loss-free CLI over ROS 1 bags, ROS 2 bags,
  rawlogs, MulRan and KITTI. ``--synthetic-imu`` feeds a stationary IMU to run LiDAR-only
  datasets.
- Pipeline YAMLs for KITTI and for most of the
  :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_ellipse_lio_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_ellipse_lio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
      source install/setup.bash

.. dropdown:: Example: run on an Oxford Spires sequence
   :icon: terminal

   .. code-block:: bash

      # Sensor poses of the Oxford Spires rig:
      LIDAR_POSE_X=0 LIDAR_POSE_Y=0 LIDAR_POSE_Z=0 LIDAR_POSE_YAW=0 LIDAR_POSE_PITCH=0 LIDAR_POSE_ROLL=0 \
      MOLA_USE_FIXED_LIDAR_POSE=true \
      IMU_POSE_X=0.018771 IMU_POSE_Y=-0.008218 IMU_POSE_Z=-0.070474 \
      IMU_POSE_YAW=-90.6263 IMU_POSE_PITCH=-0.1665 IMU_POSE_ROLL=-0.1287 \
      MOLA_USE_FIXED_IMU_POSE=true \
      mola-ellipse-lio-cli \
        -c $(ros2 pkg prefix mola_ellipse_lio_wrapper)/share/mola_ellipse_lio_wrapper/pipelines/ellipselio-oxford-spires.yaml \
        --input-rosbag2 /path/to/oxford-spires/<sequence>/raw/ros2bag/<bag> \
        --lidar-topic /hesai/pandar --imu-topic /alphasense_driver_ros/imu \
        --output-tum-path /tmp/ellipselio.tum

|


CIO-LIO
--------------------------------------
Wrapper for `CIO-LIO <https://github.com/Cionix90/cio_lio>`_ (Covariance Informed Optimization
LiDAR-Inertial Odometry).

Repository: https://github.com/MOLAorg/mola_cio_lio_wrapper

CIO-LIO started as a fork of RKO-LIO. It registers each scan, de-skewed with the IMU, against
a voxel map whose cells model their points as a plane or as a Gaussian. The wrapper builds the
upstream libraries unmodified.

It provides:

- ``mola::CioLioOdometry``, an online module loadable from a ``mola-cli`` launch YAML
  (for ROS 2 bags, ``cio_lio_from_rosbag2.yaml``).
- ``mola-cio-lio-cli``, an offline, loss-free CLI over ROS 1 bags, ROS 2 bags, rawlogs
  and KITTI (with a synthetic, stationary IMU).
- Pipeline YAMLs for KITTI and for most of the
  :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_cio_lio_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_cio_lio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash

.. dropdown:: Example: run on a FoMo sequence
   :icon: terminal

   .. code-block:: bash

      mola-cio-lio-cli \
        -c $(ros2 pkg prefix mola_cio_lio_wrapper)/share/mola_cio_lio_wrapper/pipelines/ciolio-fomo.yaml \
        --input-rosbag2 /path/to/rosbag2.mcap \
        --lidar-topic /robosense/points --imu-topic /vectornav/imu \
        --output-tum-path ciolio.tum

|


RKO-LIO
--------------------------------------
Wrapper for the work :cite:`malladi2026rkolio`.

Repository: https://github.com/MOLAorg/mola_rko_lio_wrapper

RKO-LIO avoids sensor-specific models: it integrates the IMU with a simplified motion model,
and registers each scan directly against the map, with a regularization of its own. The wrapper
builds the upstream core unmodified.

It provides:

- ``mola::RkoLioOdometry``, an online module loadable from a ``mola-cli`` launch YAML
  (for ROS 2 bags, ``rko_lio_from_rosbag2.yaml``).
- ``mola-rko-lio-cli``, an offline, loss-free CLI over ROS 1 bags, ROS 2 bags, rawlogs
  and KITTI (with a synthetic, stationary IMU).
- Pipeline YAMLs for KITTI and for most of the
  :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_rko_lio_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_rko_lio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash

.. dropdown:: Example: run on a FoMo sequence
   :icon: terminal

   .. code-block:: bash

      mola-rko-lio-cli \
        -c $(ros2 pkg prefix mola_rko_lio_wrapper)/share/mola_rko_lio_wrapper/pipelines/rkolio-fomo.yaml \
        --input-rosbag2 /path/to/rosbag2.mcap \
        --lidar-topic /robosense/points --imu-topic /vectornav/imu \
        --output-tum-path rkolio.tum

|


BIEVR-LIO
--------------------------------------
Wrapper for the work :cite:`pfreundschuh2026bievrlio`.

Repository: https://github.com/MOLAorg/mola_bievr_lio_wrapper

The map of BIEVR-LIO stores the surface in each voxel as an oriented height image, which keeps
the small details that help where there is little geometry. The wrapper builds the upstream core
unmodified.

It provides:

- ``mola::BievrLioOdometry``, an online module loadable from a ``mola-cli`` launch YAML
  (for ROS 2 bags, ``bievr_lio_from_rosbag2.yaml``).
- ``mola-bievr-lio-cli``, an offline, loss-free CLI over ROS 1 bags, ROS 2 bags, rawlogs
  and KITTI (with a synthetic, stationary IMU).
- Pipeline YAMLs for KITTI and for most of the
  :ref:`datasets with an IMU <supported_datasets>`.

.. dropdown:: Compile instructions
   :icon: code-square

   .. code-block:: bash

      mkdir -p ~/ros2_mola_ws/src/
      cd ~/ros2_mola_ws/src/

      git clone https://github.com/MOLAorg/mola_bievr_lio_wrapper.git

   .. code-block:: bash

      cd ~/ros2_mola_ws/
      rosdep install --from-paths src --ignore-src -r -y
      colcon build --symlink-install --packages-select mola_bievr_lio_wrapper \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
      source install/setup.bash

   It needs Ceres Solver 2.2 (``libceres-dev`` in Ubuntu 24.04).

.. dropdown:: Example: run on a FoMo sequence
   :icon: terminal

   .. code-block:: bash

      mola-bievr-lio-cli \
        -c $(ros2 pkg prefix mola_bievr_lio_wrapper)/share/mola_bievr_lio_wrapper/pipelines/bievrlio-fomo.yaml \
        --input-rosbag2 /path/to/rosbag2.mcap \
        --lidar-topic /robosense/points --imu-topic /vectornav/imu \
        --output-tum-path bievrlio.tum
