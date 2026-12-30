.. _dataset-conversions:

======================
Dataset conversions
======================

This page gives instructions on how to convert robotics datasets between
ROS 1 and ROS 2 bag files or live messages, MRPT's cross-platform RawLog format, and
the custom formats of popular robotics and computer vision datasets.

1. Dataset formats
---------------------------------
Robotics datasets consist of **sequences** of raw sensory data as captured by
a mobile robot, a vehicle, or just a hand-held device, as they move through the environment.

Each robotic framework or library has defined its own formats over time:

- **ROS 1** introduced `rosbags <https://wiki.ros.org/Bags>`_ (~2007) as a binary serialization
  storage for heterogeneous ROS messages.
- **ROS 2** (~2014) improved rosbags, which now can use different storage implementations (sqlite3, mcap),
  and are more efficient and flexible than older versions.
- `MRPT <https://github.com/MRPT/mrpt>`_, on which MOLA is internally based on, 
  defined its own serialized dataset format (~2005) named
  `RawLogs <https://docs.mrpt.org/reference/latest/class_mrpt_obs_CRawlog.html>`_, which is ensured
  to be portable across operating systems, backwards compatible across MRPT versions,
  and processor architecture independent.

.. note::
   Apart from these *standardized formats*, many robotic datasets have their own custom
   data layout (e.g. one binary file for each 3D LiDAR scan or image).
   MOLA reads them through *adapter modules* for the most
   popular datasets (see :ref:`list <supported_sensors>`) through unified C++ APIs
   (:ref:`doxid-classmola_1_1_offline_dataset_source`)
   or :ref:`re-publishing them to ROS <mola-dataset-to-ros>`.

|

.. _rosbag2rawlog:

2. rosbag ⇒ rawlog
----------------------------
To convert a ROS bag into a RawLog, you need two items:

- The program ``rosbag2rawlog``, and
- the **configuration file** specifying what ROS messages should be converted.

``rosbag2rawlog`` is part of `mrpt_ros_bridge <https://github.com/MRPT/mrpt_ros_bridge>`_,
which has one version for each ROS generation:

.. tab-set::

    .. tab-item:: ROS 2 bags
      :selected:

      From the ``ros2`` branch (the default one), released as a binary package:

      .. code-block:: bash

        sudo apt install ros-${ROS_DISTRO}-rosbag2rawlog

    .. tab-item:: ROS 1 bags

      From the ``ros1`` branch, built from sources in a ROS 1 (Noetic) workspace:

      .. code-block:: bash

        source /opt/ros/noetic/setup.bash
        mkdir -p ~/ros1_ws/src && cd ~/ros1_ws/src
        git clone -b ros1 https://github.com/MRPT/mrpt_ros_bridge.git
        cd ~/ros1_ws
        rosdep install --from-paths src --ignore-src -r -y
        colcon build --symlink-install

      Note that MOLA can also read ROS 1 bags directly, with no ROS 1 installation
      (see :ref:`supported_sensors`).

|

Once you have ``rosbag2rawlog`` installed it can be invoked like (ROS 2 version):

.. dropdown:: rosbag2rawlog CLI arguments
  :open:

  .. code-block:: bash

      $ rosbag2rawlog --help

      rosbag2rawlog (ROS 2)
      Usage: rosbag2rawlog [OPTIONS] bags

      Positionals:
        bags TEXT:FILE REQUIRED     Input bag files (required) (*.mcap,*.db3)

      Options:
        -h,--help                   Print this help message and exit
        -o,--output TEXT REQUIRED   Output dataset (*.rawlog)
        -c,--config TEXT:FILE REQUIRED
                                    Config yaml file (*.yml)
        --storage-id TEXT=mcap      rosbag2 storage_id format (sqlite3|mcap|...)
        --serialization-format TEXT=cdr
                                    rosbag2 serialization format (cdr)
        -w,--overwrite              Force overwrite target file without prompting.
        -b,--base-link TEXT=base_link
                                    Reference /tf frame for the robot frame (Default: 'base_link')


For example:

.. code-block:: bash

    $ rosbag2rawlog -c config.yaml -o output.rawlog  input.mcap

With the ``config.yaml`` file created as explained below.


2.1. YAML config file format
==============================
``rosbag2rawlog`` needs an input configuration file to determine **what ROS messages** in the bag are to be **imported**.
The rest will be discarded, after emitting a warning to the terminal.

.. dropdown:: Example: basic Ouster LiDAR import
  :open:

  .. code-block:: yaml

    # Config file for rosbag2rawlog. It must contain a top-level "sensors" node
    sensors:
      # Then, one node per sensor to convert. This name will be used as
      # sensorLabel in MRPT observations.
      lidar:
        # Type: C++ class name (see mrpt::obs)
        type: 'CObservationPointCloud'
        topic: '/ouster/points'
        # If uncommented, /tf data will be ignored for this sensor pose:
        #fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg''

.. dropdown:: Example: Newer College Dataset import

  .. code-block:: yaml

    # Config file for rosbag2rawlog. It must contain a top-level "sensors" node
    sensors:
      # Then, one node per sensor to convert. This name will be used as 
      # sensorLabel in MRPT observations.
      lidar:
        # Type: C++ class name (see mrpt::obs)
        type: 'CObservationPointCloud'
        # Parameters for this particular type of sensor.
        # Topic to subscribe for the pointcloud:
        topic: '/os_cloud_node/points'
        fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg''

      cam0:
        type: 'CObservationImage'
        image_topic: '/alphasense_driver_ros/cam0/compressed'
        fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg''


.. dropdown:: Example: Oxford Spires Dataset

  To import sequences from the `Oxford Spires dataset <https://dynamic.robots.ox.ac.uk/datasets/oxford-spires/>`_ to MRPT format:

  .. code-block:: yaml

    # Config file for rosbag2rawlog. It must contain a top-level "sensors" node
    sensors:
      # Then, one node per sensor to convert. This name will be used as
      # sensorLabel in MRPT observations.
      lidar:
        # Type: C++ class name (see mrpt::obs)
        type: "CObservationPointCloud"
        # Parameters for this particular type of sensor.
        # Topic to subscribe for the pointcloud:
        topic: "/hesai/pandar"
        fixed_sensor_pose: "0.0 0.0 0.124 180 0 0" # 'x y z yaw_deg pitch_deg roll_deg'

        # pCL_CI             : (x,y,z,yaw,pitch,roll)=(-0.0078,-0.0190,0.0705,90.63deg,-0.13deg,0.17deg)
        #T_base_imu_t_xyz_q_xyzw: [-0.018, 0.006, 0.058, 0.0, 0.0, 0.707, 0.707]   # qx qy qz qw
        #T_base_lidar_t_xyz_q_xyzw: [0.0, 0.0, 0.124, 0.0, 0.0, 1.0, 0.0]   # qx qy qz qw

      imu:
        type: "CObservationIMU"
        topic: "/alphasense_driver_ros/imu"
        fixed_sensor_pose: "-0.018 0.006 0.058 90 0 0" # 'x y z yaw_deg pitch_deg roll_deg'

    #  cam0:
    #    type: "CObservationImage"
    #    image_topic: "/alphasense_driver_ros/cam0/debayered/image/compressed"
    #    fixed_sensor_pose: "0 0 0 0 0 0" # 'x y z yaw_deg pitch_deg roll_deg'' # COMPUTE PROPERLY!


.. dropdown:: Example: LiDAR + wheels odometry from /odom

  .. code-block:: yaml

    # Config file for rosbag2rawlog. It must contain a top-level "sensors" node
    sensors:
      # Then, one node per sensor to convert. This name will be used as
      # sensorLabel in MRPT observations.
      lidar:
        # Type: C++ class name (see mrpt::obs)
        type: 'CObservationPointCloud'
        topic: '/ouster/points'
        # If uncommented, /tf data will be ignored for this sensor pose:
        #fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg''
      odom:
        type: 'CObservationOdometry'
        topic: '/odom'

.. dropdown:: Example: LiDAR + wheels odometry from /tf

  .. code-block:: yaml
    
    # Config file for rosbag2rawlog. It must contain a top-level "sensors" node
    sensors:
      # Then, one node per sensor to convert. This name will be used as
      # sensorLabel in MRPT observations.
      lidar:
        # Type: C++ class name (see mrpt::obs)
        type: 'CObservationPointCloud'
        topic: '/ouster/points'
        # If uncommented, /tf data will be ignored for this sensor pose:
        #fixed_sensor_pose: "0 0 0 0 0 0"  # 'x y z yaw_deg pitch_deg roll_deg''

    # If provided, odometry observations will be generated from /tf messages
    # from `odom_frame_id` to `base_link` (frame_id can be changed via cli arguments):
    odom_from_tf:
        sensor_label: 'odom'  # mandatory entry
        #odom_frame_id: '/odom'

.. dropdown:: Example: RGB-D camera (depth, color and camera_info topics)

  RGB-D and depth cameras become ``CObservation3DRangeScan`` observations, built out of a
  depth image, an optional intensity (color or infrared) image and the ``camera_info`` of
  each. Images may be raw (``sensor_msgs/Image``) or, if their topic ends in
  ``/compressed`` or ``/compressedDepth``, as recorded by ``image_transport``. Needs a
  ``mrpt_libros_bridge`` newer than 4.2.0.

  .. code-block:: yaml

    sensors:
      kinect:
        type: 'CObservation3DRangeScan'
        topic: '/kinect/depth/image_raw'                  # 16UC1 (mm), 32FC1 (m), or compressedDepth
        intensity_topic: '/kinect/rgb/image_raw/compressed'  # optional
        #camera_info_topic: ...            # default: sibling "camera_info" topic
        #intensity_camera_info_topic: ...  # default: sibling "camera_info" topic
        #max_time_offset: 0.010            # [s] to pair depth and intensity frames
        #max_range: 10.0                   # [m]
        #intensity_16bit_scale: 1.0        # mono16 intensity (e.g. infrared) into 8 bits
        #intensity_channel: visible        # or "ir"
        #fixed_sensor_pose: "0 0 0 0 0 0"  # depth camera, +X forward

    # For robots running in a namespace (default: /tf and /tf_static):
    #tf_topic: '/my_robot/tf'
    #tf_static_topic: '/my_robot/tf_static'

  Frames that cannot be converted (no ``camera_info`` yet, no ``/tf``, or no counterpart
  image within ``max_time_offset``) are counted and reported at the end.


|


3. rawlog ⇒ ROS
----------------------------
For ROS 2 only: there is no ROS 1 writing path.

To write a ROS 2 bag (``.mcap`` or ``.db3``), use ``rawlog2rosbag``, from the ROS package
``rawlog2rosbag`` of `mrpt_ros_bridge <https://github.com/MRPT/mrpt_ros_bridge>`_:

.. code-block:: bash

    sudo apt install ros-${ROS_DISTRO}-rawlog2rosbag

    rawlog2rosbag -i dataset.rawlog -o dataset_bag/

Run it with ``--help`` for its options (storage format, frames, images, ground truth).

To replay a rawlog as live ROS 2 topics instead, use the ``mola_input_rawlog`` module as
the dataset source of :ref:`a MOLA system with the ROS 2 bridge <mola-dataset-to-ros>`.


|


.. _ros1_to_ros2:

4. ROS1 ⇒ ROS2
----------------------------
MOLA reads ROS 1 bags directly (see :ref:`supported_sensors`). To use them with ROS 2 tools,
they can be converted to ROS 2 bags.

You can use the Python package ``rosbags`` to `perform the conversion <https://ternaris.gitlab.io/rosbags/topics/convert.html>`_,
like in this example:

  .. code-block:: bash
    
    rosbags-convert --src my_ros1.bag --dst my_ros2.mcap --dst-storage mcap


An alternative is to convert them to RawLogs with the ROS 1 version of
:ref:`rosbag2rawlog <rosbag2rawlog>`, then use them as input to MOLA.


|

.. _mola-dataset-to-ros:

5. MOLA data set module ⇒ ROS
------------------------------

All you need is to put together a :ref:`MOLA launch YAML file <yaml_slam_cfg_file>` with:

- A dataset source module.
- The ros2bridge module.

and launch it using `mola-cli`. See existing ROS launch examples
under `ros2-launch (mola_demos package) <https://github.com/MOLAorg/mola/tree/develop/mola_demos/ros2-launchs>`_,
with corresponding MOLA cli launch files in the `mola-cli-launchs <https://github.com/MOLAorg/mola/tree/develop/mola_demos/mola-cli-launchs>`_ directory.

.. dropdown:: Example #1: play back a KITTI dataset sequence to ROS 2
  :open:

  .. code-block:: bash

    ros2 launch mola_demos ros-kitti-play.launch.py kitti_sequence:=01

  Result: the mola_viz GUI + RViz.

  .. figure:: https://mrpt.github.io/imgs/screenshot_mola_demo_kitti_replay_to_ros.jpg
    :width: 600

.. dropdown:: Example #2: play back a Mulran dataset sequence to ROS 2
  :open:

  Refer to the :ref:`complete tutorial <tutorial-mulran-replay-to-ros2>`.

|

.. _pointcloud-to-mm:

6. Point-cloud files ⇒ ``.mm`` metric maps
--------------------------------------------

In some cases, you may want to **import point-cloud files** in popular formats (e.g. PCD, LAS, etc.)
as a **layer within a metric map** in :ref:`mp2p_icp's metric map format <mp2p_icp_basics>` (``*.mm`` files).
Providing specialized converter programs for each format would require depending on many larger libraries
so, instead of that approach, ``mp2p_icp`` provides one single program (:ref:`app_txt2mm`) to **import
point-cloud files in text format** (e.g. ``.txt``, ``.csv``).

Therefore, the remaining step is to convert your point-cloud files to text format. Common cases are described below:

6.1. PCD files
===============

PCD files are serialized point-clouds as defined in the `PCL <https://pointclouds.org/>`_ library.

.. dropdown:: Example python script to convert PCD to text

  .. code-block:: python

    #!/bin/env python3
    # Save as 'pcd2txt.py'

    import open3d as o3d
    import numpy as np
    import pandas as pd

    import sys

    # Load PCD file
    pcd = o3d.io.read_point_cloud(sys.argv[1])

    # Convert to numpy array
    points = np.asarray(pcd.points)

    # If colors exist
    if pcd.has_colors():
        colors = np.asarray(pcd.colors)
        data = np.hstack((points, colors))
        header = "# x y z r g b"
    else:
        data = points
        header = "# x y z"

    # Save to TXT
    np.savetxt(sys.argv[1] + ".txt", data, fmt="%.6f", header=header, comments='')


  Then, you can convert a PCD file to text format with:

  .. code-block:: bash

      ./pcd2txt.py input.pcd


6.2. LAS files
===============

LAS files can be converted to text format using the ``las2txt`` (or ``las2txt64``) program,
which is part of the `LAStools <https://rapidlasso.com/lastools/>`_ library.

Once installed or built from sources, you can convert a LAS file to text format with:

.. code-block:: bash

    # If you only want XYZ coordinates (no color):
    las2txt64 -i input.las -o output.txt -parse xyz

    # For .las files with RGB color:
    las2txt64 -i input.las -o output.txt -parse xyzRGB -scale_RGB_to_8bit

|

7. KITTI raw recordings ⇒ ROS 2
--------------------------------
The raw recordings of `KITTI <https://www.cvlibs.net/datasets/kitti/raw_data.php>`_ are not
published as bags. ``mola-kitti-raw-to-rosbag2``, installed with ``mola_lidar_odometry``,
converts their "unsynced+unrectified" files (``*_extract.zip``, no need to unzip them), which
have the scans without motion compensation and the IMU at 100 Hz:

.. code-block:: bash

    # Its Python dependencies, in a virtual environment:
    python3 -m venv ~/kitti-raw-env
    source ~/kitti-raw-env/bin/activate
    pip install numpy scipy rosbags

    # Sequence 04 of the odometry benchmark. A raw drive can also be given by its name:
    mola-kitti-raw-to-rosbag2 --raw-dir /path/to/kitti-raw --out /path/to/kitti-raw-bags 04

Run it with ``--help`` for the expected files and all the options. The result is the input of the
``mola-lo-gui-kitti-raw`` and ``mola-lo-cli-kitti-raw`` launchers: see :ref:`supported_datasets`.
