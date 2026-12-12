.. _mola-launcher:
.. _mola_main_cli_tools:

======================================
mola-cli and command-line tools
======================================

The ``mola_launcher`` package provides ``mola-cli``, the program that runs MOLA
systems, and ``mola-yaml-parser``, to test the YAML pre-processor.

----

.. index::
   single: mola-cli

.. _mola_cli:

Application: ``mola-cli``
##########################

``mola-cli`` is the most-common entry point to the MOLA system for users.
Refer to `the example launch files in mola_demos <https://github.com/MOLAorg/mola/tree/develop/mola_demos/mola-cli-launchs>`_ for real examples to launch and run SLAM systems.

-------------
SYNOPSIS
-------------

.. code-block:: none

    USAGE:

       mola-cli [OPTIONS] [config...]


    POSITIONALS:

       config TEXT ...
         Input YAML config file(s) (*.yaml). If more than one file is given,
         all of them are loaded and their `modules` sections are merged
         together into a single running system.

    OPTIONS:

       -h,  --help
         Print this help message and exit.

       -v,  --verbosity TEXT
         Verbosity level: ERROR|WARN|INFO|DEBUG (Default: INFO)

       -p,  --profiler
         Enable time profiler by default in all modules (Default: NO)

       --profiler-whole
         Enable whole-history time profiler in all modules (Default: NO). **DO
         NOT** use in production, only to benchmark short runs (unbounded
         memory usage)

       --offline-replay
         Offline replay mode: dataset entries are delivered in order, each one
         once every module is idle, so no input is dropped and runs are
         reproducible. All data sources must be offline datasets. Same as the
         environment variable MOLA_OFFLINE_REPLAY=true.

       --rtti-list-all
         Loads all MOLA modules, then list all classes registered via
         mrpt::rtti, and exits.

       --rtti-children-of TEXT
         Loads all MOLA modules, then list all known classes that inherit from
         the given one, and exits.

       --list-modules
         Loads all MOLA modules, then list them. It also shows the list of
         paths in which the program looks for module dynamic libraries, then
         exits.



Notes:

  - Finer-control of the verbosity for individual modules is possible by using the `verbosity` variable in the YAML launch file, see: :ref:`yaml_slam_cfg_file`.
  - Each YAML file keeps the same self-contained structure described in
    :ref:`yaml_slam_cfg_file` (a top-level ``modules`` entry). When several
    files are given, ``mola-cli`` processes them in the order given on the
    command line, instantiating the ``modules`` of each one into the same
    running system. Module ``name``\ s must be unique across **all** the given
    files.

Example: Launching a SLAM system with performance details at end:

.. code-block:: none

  mola-cli kitti_lidar_slam.yml -p


Example: Launching a SLAM system whose sensors, pipeline, and visualization
are defined in separate, reusable files:

.. code-block:: none

  mola-cli sensors.yaml pipeline.yaml visualization.yaml


Example: To list all known ICP solvers:

.. code-block:: none

  mola-cli --rtti-children-of mp2p_icp::Solver

  Listing children of class: mp2p_icp::Solver
  mp2p_icp::Solver_GaussNewton
  mp2p_icp::Solver_Horn
  mp2p_icp::Solver_OLAE


.. _mola_cli_offline_replay:

Offline replay mode
-------------------

By default, dataset sources replay in real time (scaled by their
``time_warp_scale``): a module that falls behind has to drop input, so results
depend on the speed of the computer and change from run to run. That is the
right test of a system meant to run on a robot.

To evaluate on a dataset instead, use ``mola-cli --offline-replay`` (or set
``MOLA_OFFLINE_REPLAY=true``): the dataset entries of all sources are merged in
timestamp order and each one is delivered only once every module that reports
its activity (``mola::BusyStatusProvider``) is idle, so nothing is dropped and
two runs give identical results, as long as the modules themselves do not
depend on timing (see below). At the end of the input, those modules flush any
data they were holding back, and then the usual end-of-dataset behavior follows
(e.g. ``quit_mola_app_on_dataset_end``). See :ref:`concept_offline_replay`.

This mode needs a MOLA release newer than 3.8.0, and the ``mola-lo-gui-*``
examples below a mola_lidar_odometry release newer than 3.8.0.

Example: any MOLA system whose data sources are datasets, with the flag or with
the environment variable:

.. code-block:: none

  mola-cli --offline-replay my_system.yaml
  MOLA_OFFLINE_REPLAY=true mola-cli my_system.yaml

Example: LiDAR odometry with the 3D GUI, through the ``mola-lo-gui-*``
:ref:`launchers <launching_mola_lo>`, which pass the flag on to ``mola-cli``:
never faster than real time (the default playback rate, x1.0), never faster
than twice real time, or as fast as possible. See :ref:`gui_vs_cli`.

.. code-block:: none

  mola-lo-gui-kitti 00 --offline-replay
  MOLA_TIME_WARP=2 mola-lo-gui-kitti 00 --offline-replay
  MOLA_TIME_WARP=0 mola-lo-gui-kitti 00 --offline-replay

Example: the same, headless, on the MulRan extract of ``mola_test_datasets``,
saving the trajectory and quitting at the end; then the offline CLI on the same
data, which gives an identical trajectory:

.. code-block:: none

  RAWLOG=$(ros2 pkg prefix mola_test_datasets)/share/mola_test_datasets/datasets/mulran/mulran_KAIST01_extract.rawlog

  MOLA_WITH_GUI=false MOLA_TIME_WARP=0 MOLA_QUIT_ON_DATASET_END=true \
  MOLA_SAVE_TRAJECTORY=true MOLA_TUM_TRAJECTORY_OUTPUT=gui.tum \
    mola-lo-gui-rawlog $RAWLOG --offline-replay

  mola-lo-cli-rawlog $RAWLOG --output-tum-path cli.tum

  md5sum gui.tum cli.tum

Example: LiDAR odometry on a rawlog with ``mola-cli`` and the launch file
directly, headless, as fast as possible, saving the trajectory and quitting at
the end. Without a launcher, the rawlog setting and the settings of the offline
CLI (see below) are given explicitly:

.. code-block:: none

  MOLA_WITH_GUI=false MOLA_TIME_WARP=0 MOLA_QUIT_ON_DATASET_END=true \
  MOLA_INPUT_RAWLOG=dataset.rawlog MOLA_INPUT_RAWLOG_READ_ALL_FIRST=true \
  MOLA_ASYNC_BACKEND=false MOLA_DROP_STALE_SCANS=false MOLA_INCREMENTAL_MAP_ASYNC_REBUILD=false \
  MOLA_SAVE_TRAJECTORY=true MOLA_TUM_TRAJECTORY_OUTPUT=trajectory.tum \
    mola-cli --offline-replay \
    $(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/mola-cli-launchs/lidar_odometry_from_rawlog.yaml

Details:

- **Data sources.** Every data source must be an offline dataset
  (``mola::OfflineDatasetSource``): ROS 2 and ROS 1 bags, rawlogs, directories
  of ``.bin`` scans, KITTI, KITTI-360, MulRan and Paris-Luco. Any other source
  stops ``mola-cli`` at startup with an error: live sensors, the ROS 2 bridge
  (also when it only publishes the outputs), the Ouster input (also on a PCAP or
  OSF recording, so not with ``mola-lo-gui-ouster*``), ``mola::VideoDataset``
  and ``mola::EurocDataset``. Filters are fine, and waited for like any other
  module.
- **Rawlogs** need ``read_all_first: true`` (``MOLA_INPUT_RAWLOG_READ_ALL_FIRST=true``
  with the MOLA-LO launch file, which ``mola-lo-gui-rawlog`` sets in this mode).
  Otherwise, the replay stops at once with an error.
- **Speed.** The playback rate of the sources (``time_warp_scale``, which the
  MOLA-LO launch files take from ``MOLA_TIME_WARP``, or the rate selected in the
  dataset panel of the GUI) is a speed limit, measured on the dataset
  timestamps: the replay never runs faster, and waits instead of dropping input
  when the modules are slower. ``0`` means as fast as possible. The panel has no
  such entry, so start with ``MOLA_TIME_WARP=0`` for that (the panel still shows
  x1.0); picking a rate in the panel caps the speed again. (Outside this mode, a
  rate of ``0`` stops the playback.) With several sources, the rate of the first
  one by module name applies.
- **Pause** works from the dataset panel, and so does starting paused
  (``start_paused``): the replay waits while any source is paused. **Seeking**
  with the slider of the panel has no effect in this mode.
- **End of the dataset.** Once every entry has been delivered and processed,
  the log shows a line like
  ``Offline replay done: 1001 dataset entries, 1001 observations, in 2.9 s.``
  Then, with ``quit_mola_app_on_dataset_end: true``
  (``MOLA_QUIT_ON_DATASET_END=true`` in the MOLA-LO launch files), ``mola-cli``
  quits and the modules save their outputs. Otherwise, it keeps running until
  it is closed or stopped with Ctrl+C, e.g. to look at the result in the GUI.
- **Errors.** If the replay itself stops on an error (a dataset entry that
  cannot be read, a module that throws while processing an entry, a rawlog
  without ``read_all_first``), ``mola-cli`` exits with code 1, as it does at
  startup for a source that is not an offline dataset. Other failures end it
  with code 0, as in timed playback, e.g. a module that cannot initialize (such
  as a missing dataset file); so does Ctrl+C. Scripts should also check that
  the ``Offline replay done`` line is in the log.
- **Modules.** The replay only waits for the modules that report their
  activity (``mola::BusyStatusProvider``), and for those that process each
  input before returning from ``onNewObservation()``: see
  :ref:`concept_offline_replay`. Modules may also have real-time behaviors of
  their own that make results depend on timing. For the LiDAR odometry, use the
  settings of its offline CLI: ``MOLA_ASYNC_BACKEND=false``,
  ``MOLA_DROP_STALE_SCANS=false`` and
  ``MOLA_INCREMENTAL_MAP_ASYNC_REBUILD=false`` (explained in
  :ref:`gui_vs_cli`). The ``mola-lo-gui-*`` launchers set them in this mode.

Number of threads
-----------------

The parallel algorithms of all modules (TBB) use, at most, as many threads as
**physical CPU cores** the process may run on, and **no more than 4**. LiDAR
odometry runs many short parallel loops per scan that do not scale much past a
few threads, while idle TBB workers spin (yielding in a loop) waiting for the
next loop, so every extra worker burns CPU that the rest of the robot software
needs. The extra hardware threads of a core (SMT, Hyper-Threading) add no
computing power at all. Results do not depend on the number of threads (the
parallel sums are deterministic): trajectories are identical.

Measured on an 8-core, 16-thread CPU with ``mola_lidar_odometry`` on KITTI,
Oxford Spires, GrandTour, VBR and a ground robot, against 8 threads:

- Replaying at the sensor rate (as on a robot), 4 threads use 22 to 29 % less
  CPU for 3 to 6 ms more per scan, and 2 threads 39 to 49 % less CPU for 7 to
  17 ms more per scan, with no more dropped scans than 8 threads.
- Offline, as fast as possible, 4 threads use 24 to 31 % less CPU for 0 to 17 %
  more time; 2 threads 41 to 48 % less CPU for 6 to 45 % more time.

Set the environment variable ``MOLA_MAX_THREADS`` to another positive number to
change it: higher where the time per scan matters more than the CPU, e.g. a
dense LiDAR at a high rate on a dedicated computer, or ``2`` to fit more
parallel jobs on one machine (batch evaluation, CI). ``mola-lidar-odometry-cli``
does the same.


----

.. index::
   single: mola-yaml-parser

.. _mola_yaml_parser:

Application: ``mola-yaml-parser``
###################################

``mola-yaml-parser`` is a CLI program that parses YAML files using MOLA-specific
extensions (see :ref:`yaml_extensions`), and outputs the result to ``cout``.

-------------
SYNOPSIS
-------------

.. code-block:: none

    USAGE:

       mola-yaml-parser [OPTIONS] YAML_file


    POSITIONALS:

       YAML_file TEXT REQUIRED
         Input YAML file (required) (*.yml)

    OPTIONS:

       -h,  --help
         Print this help message and exit.

       --no-includes
         Disables solving YAML `$include{}`s (Default: NO)

       --no-cmd-runs
         Disables solving YAML `$(cmd)`s (Default: NO)

       --no-env-vars
         Disables solving YAML `${xxx}`s (Default: NO)


Example:

.. code-block:: none

    mola-yaml-parser --no-env-vars demos/kitti_lidar_slam.yml



----

.. index::
   pair: module; mola-launcher

C++ library: `mola-launcher`
#############################

See :ref:`the mola_launcher C++ API <doxid-group__mola__launcher__grp>`.
