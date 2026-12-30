.. _supported_sensors:

======================
Sensors and datasets
======================

This page lists the ways to feed sensory data into a MOLA system, offline from
a recording or online from a live sensor.

Every option below implements the same ``RawDataSourceBase`` interface, so the
choice of input is independent of the choice of odometry, SLAM or localization
algorithm: the same pipeline runs unchanged on a rosbag, on a rawlog, or on a
live LiDAR.

|

1. Offline: from a recording
------------------------------

Generic formats
================

.. list-table::
   :widths: 22 33 45
   :header-rows: 1

   * - Format
     - Reader module
     - Run LiDAR odometry on it with
   * - **ROS 2 bag** (``.mcap``, sqlite3)
     - `mola_input_rosbag2 <https://github.com/MOLAorg/mola/tree/develop/mola_input_rosbag2>`_
     - ``mola-lo-gui-rosbag2 <bag>`` (GUI) or
       ``mola-lo-cli-rosbag2 <bag>`` (offline)
   * - **ROS 1 bag** (``.bag``)
     - `mola_input_rosbag1 <https://github.com/MOLAorg/mola_input_rosbag1>`_,
       which needs **no ROS 1 installation**
     - ``mola-lo-gui-rosbag1 <bag> [more bags]`` or
       ``mola-lo-cli-rosbag1 <bag> [more bags]``
   * - **MRPT rawlog** (``.rawlog``)
     - `mola_input_rawlog <https://github.com/MOLAorg/mola/tree/develop/mola_input_rawlog>`_
     - ``mola-lo-gui-rawlog <file.rawlog>`` or
       ``mola-lo-cli-rawlog <file.rawlog>``
   * - **KITTI-style directories** (``.bin``)
     - `mola_input_lidar_bin_dataset <https://github.com/MOLAorg/mola/tree/develop/mola_input_lidar_bin_dataset>`_
     - No odometry launcher yet; to **replay** one, use
       ``mola-cli $(ros2 pkg prefix mola_demos)/share/mola_demos/mola-cli-launchs/lidar_bin_directory_just_replay.yaml``

.. note::
   The ``mola-lo-*`` launchers are installed by ``mola_lidar_odometry``. Each is
   a thin wrapper that picks the right ``mola-cli`` launch file (GUI) or supplies
   the right flags to ``mola-lidar-odometry-cli`` (offline), so you do not have to
   pass ``-c <pipeline.yaml>`` and ``--state-estimator-param-file`` yourself.
   Run any of them with no arguments to see its usage, and see
   :ref:`Launching MOLA-LO <launching_mola_lo>` for the underlying commands.

.. note::
   Several bags can be replayed **jointly as one merged stream**, which is what
   datasets publishing one bag per topic require. See
   :ref:`the LO launchers <mola_lo_apps>`.

To convert between these formats, see :ref:`dataset conversions <dataset-conversions>`.

Public benchmark datasets
==========================

MOLA ships a **ready-to-run launcher per dataset**, so you do not have to work
out its topic names, frame ids, extrinsics or per-dataset tuning yourself. Each
comes in two flavors: ``mola-lo-gui-<name>`` for interactive replay with the
3D GUI, and ``mola-lo-cli-<name>`` for offline batch processing at full speed.

The list of supported datasets, with one page each (where to put the data, the exact
commands, and every tuned default with the reasoning behind it), is in
:ref:`supported_datasets`. KITTI, KITTI-360, MulRan and Paris-Luco are read in their
original layout, by the modules of
`mola_academic_datasets <https://github.com/MOLAorg/mola_academic_datasets>`_. FoMo,
Odyssey and the raw recordings of KITTI have to be converted to a ROS 2 bag first. The rest
are read from the bags that their authors publish. For example:

.. code-block:: bash

    # Interactive replay with the GUI:
    mola-lo-gui-mulran KAIST01

    # The same sequence, offline and as fast as the machine allows:
    mola-lo-cli-mulran KAIST01 --output-tum-path mulran-kaist01.tum

    # With the GUI, but processing every scan, in order, like the offline run:
    mola-lo-gui-mulran KAIST01 --offline-replay

Every launcher prints its own usage, including the dataset-specific
environment variables it honors, when run with no arguments (except the ones of
Paris-Luco, which has a single sequence and just runs). For
``--offline-replay``, see :ref:`mola_cli_offline_replay`.

There is also a reader for `EuRoC <https://doi.org/10.1177/0278364915620033>`_ (stereo cameras and
IMU, without LiDAR), ``mola_input_euroc_dataset``. To replay a sequence, use
``mola-cli $(ros2 pkg prefix mola_demos)/share/mola_demos/mola-cli-launchs/euroc_stereo_just_replay.yaml``,
with ``EUROC_BASE_DIR`` and ``EUROC_SEQ`` in the environment.

.. seealso::
   :ref:`Launching MOLA-LO <launching_mola_lo>` for the full reference, and
   :ref:`mola_lo_pipelines` for the parameters these launchers set.

|

2. Online: from a live sensor
-------------------------------

.. list-table::
   :widths: 30 70
   :header-rows: 1

   * - Path
     - When to use it
   * - **ROS 2 topics**, via
       `mola_bridge_ros2 <https://github.com/MOLAorg/mola/tree/develop/mola_bridge_ros2>`_
     - The usual choice: your sensor already has a ROS 2 driver publishing
       ``sensor_msgs/PointCloud2``, ``sensor_msgs/Imu``, ``/tf``, …
       See the :ref:`ROS 2 node <mola_lo_ros>` and the
       :ref:`ROS 2 configurations cookbook <mola_ros2_cookbook>`.
   * - **Ouster native SDK**, via
       `mola_input_ouster <https://github.com/MOLAorg/mola_input_ouster>`_
     - Direct connection to an Ouster sensor (or replay of a PCAP/OSF
       recording) with no ROS middleware in the loop. Launchers:
       ``mola-lo-gui-ouster``, and ``mola-lo-gui-ouster-rev8`` for Rev8
       high-resolution models (e.g. OS-1-MAX): see :ref:`dataset_ouster`.
   * - **mrpt-hwdrivers**
     - Direct connection to sensors supported by MRPT without ROS: 2D lidars
       (Hokuyo, SICK, RP-Lidar, Ibeo), Velodyne 3D lidars, cameras (OpenCV /
       ffmpeg / Bumblebee2), depth sensors (Kinect, OpenNI2), IMUs (xSens,
       KVH DSP3000), and NMEA or Novatel GNSS receivers.

|

3. What if my sensor or dataset is not listed?
------------------------------------------------

Nothing above is a special case in the odometry code. If your data is in a
ROS 1 or ROS 2 bag, or in a rawlog, MOLA can already read it: what the
per-dataset launchers add is only the knowledge of *which topic is which*.
Point the generic launcher at your recording and name the topics:

.. code-block:: bash

    MOLA_LIDAR_TOPIC=/ouster/points \
    MOLA_IMU_TOPIC=/ouster/imu \
    mola-lo-gui-rosbag2 /path/to/your/dataset.mcap

See :ref:`the rosbag2 launcher <mola_lo_gui_rosbag2>` for the full list of
options, including what to do when your bag has no ``/tf``.

|

.. _lidar_beam_correction:

4. LiDAR beam elevation correction at the data source
-------------------------------------------------------

Any MOLA data source can correct the elevation angle of the beams of a
spinning LiDAR while its point clouds are read, so every consumer (odometry
modules, the GUI, an exported rawlog) gets corrected points, with no need for a
corrected copy of the recording. It is **off by default**. To measure the correction
of your LiDAR, see the :ref:`LiDAR vertical bend check <lidar-vertical-bend-check-online>`.

Corrections are defined per sensor, in the common parameters of the data
source module:

.. code-block:: yaml

    modules:
      - type: mola::Rosbag2Dataset
        name: dataset_input
        lidar_beam_correction:
          /lidar/points:            # sensor label or, in rosbag sources, topic
            d_elevation_deg: 0.1    # one value for all points, or
            # d_elevation_deg: {0: 0.05, 1: -0.03, 5: 0.02}   # a table per ring
            # beam_origin_m: 0.015  # optional
        # or: lidar_beam_correction_file: /path/to/corrections.yaml
        params:
          # ...

- ``d_elevation_deg`` is what must be added to the reported elevation (true
  minus reported), in degrees: a positive value raises far points. Each value
  must be within (-90, 90) degrees. The range of a point does not change, and
  neither does its azimuth as long as the corrected elevation stays within
  ±90 degrees. With a table per ring, the points of rings without a row are
  left untouched, and the cloud needs a per-point ``ring`` field.
- ``beam_origin_m``: radius of the circle on which the beam origins lie, for
  sensors whose beams do not start at the sensor origin. Default: 0.
- ``lidar_beam_correction_file`` names a YAML file with such a map of sensors.
  It is the configuration format of
  `lidar_bag_correction <https://github.com/MOLAorg/lidar_bag_correction>`_,
  which writes corrected copies of bags instead: both give the same points.
- If neither parameter is present, the environment variable
  ``MOLA_BEAM_CORRECTION_YAML`` is used as ``lidar_beam_correction_file``
  (unset or empty: no correction). This is the way to enable the correction in
  programs that build the data source configuration internally, such as
  ``mola-lidar-odometry-cli``.
- If any of the two parameters is present, the environment variable is not
  used, whatever the value of the parameter: an empty path in
  ``lidar_beam_correction_file``, or a null value or an empty map in
  ``lidar_beam_correction``, means no correction, which lets a configuration
  switch off the environment variable. Giving both parameters is an error.
- Only data sources apply the correction. Filter modules
  (``mola::FilterBase``) never do, since what they receive was already
  corrected by its data source: they ignore the environment variable, and
  giving them any of the two parameters is an error.

Points are corrected in the frame of the sensor, before any consumer sees
them, and each cloud is corrected only once. Null points (0,0,0), points with
non-finite coordinates and points closer than 1 cm to their beam origin are
never modified, nor is any other point field. Only point cloud observations
(``mrpt::obs::CObservationPointCloud``) are supported: naming a sensor that
provides another type of observation is an error, and so is an unknown
parameter. A sensor that is not named is not modified.

For each corrected sensor, one line is logged (level INFO) with its first
corrected cloud, and nothing is logged when there is no correction:

.. code-block:: text

    lidar_beam_correction: sensor='/lidar/points' sensorLabel='lidar' d_elevation_deg=0.1 beam_origin_m=0 (source: yaml)

The source is ``yaml``, ``file <path>`` or ``environment, file <path>``.

.. note::

   Clouds read with the random access API of datasets
   (``mola::OfflineDatasetSource``, used by ``mola-lidar-odometry-cli``) are
   corrected by ``mola_input_rosbag2``, and by ``mola_input_rosbag1`` in the
   versions that call ``applyLidarBeamCorrection()`` on the observations they
   create. Other dataset modules only correct the observations they publish
   during playback. Do not apply the correction to recordings that already hold
   corrected points. A cloud stored in an external file is corrected in
   memory only: if a consumer unloads it and loads it again, it gets the
   points as stored.

.. index::
   single: supported sensors
