.. _troubleshooting:

=================
Troubleshooting
=================

Symptoms that come up repeatedly, and what is usually behind them.

Nothing happens, or the odometry stops
---------------------------------------

``unknown class name`` when using the smoother
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The smoother state estimator lives in its own library. Since
mola_lidar_odometry 3.2.0, ``mola-lidar-odometry-cli`` links it in at build
time whenever ``mola_state_estimation_smoother`` is installed, so this error
means an older release or a build that did not find that package. Rebuild the
CLI with the smoother installed, or load it explicitly:

.. code-block:: bash

   mola-lidar-odometry-cli -l libmola_state_estimation_smoother.so ...


The trajectory freezes part-way through and never resumes
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

If the IMU stops publishing mid-run, every later scan waits for data that
will never arrive. MOLA bounds that wait with
``max_time_to_wait_for_imu`` (default 0.5 s) and degrades to LiDAR-only,
picking the IMU back up by itself if it returns. If you have set that
parameter to ``0``, the wait is unbounded by design and a dead IMU stalls the
run permanently and silently.

Check whether the IMU actually covers the whole bag before assuming the
odometry is at fault.


The map looks wrong
--------------------

Every scan is smeared or skewed
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The clouds probably carry no **per-point timestamps**, so the whole scan is
treated as captured at one instant and no deskewing can happen. Most drivers
publish them; some do not. At road speed the distortion is plainly visible,
not a rounding error.


The trajectory tracks the sensor, not the vehicle
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Neither ``/tf`` nor ``/tf_static`` carries a usable ``base_link`` to LiDAR
transform, so MOLA has nothing to compose with. A transform published
dynamically on ``/tf`` works just as well as a static one; check both before
concluding it is missing. Either publish it, or state it yourself with
``MOLA_USE_FIXED_LIDAR_POSE=true`` and the ``LIDAR_POSE_*`` variables. See
:ref:`your_own_rosbag`.


Two runs of the same data give different answers
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Expected, if you used the GUI: it paces in real time and drops scans. Use the
offline CLI instead, or add ``--offline-replay`` to the ``mola-lo-gui-*``
launcher, which needs MOLA and mola_lidar_odometry 3.9.0 or newer (see
:ref:`mola_cli_offline_replay`). With mola_lidar_odometry 3.3.0 or older and the
``mola::IncrementalPointCloud`` local map, also set
``MOLA_INCREMENTAL_MAP_ASYNC_REBUILD=false``, which newer CLIs default to.
Then verify with ``md5sum``
that two runs are identical before comparing anything. Pinning threads is
only needed with releases older than mp2p_icp 3.0.0 and MOLA 3.2.0.
:ref:`gui_vs_cli` explains why.


ROS 2 frames and topics
------------------------

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Symptom
     - Most common cause
   * - ``"base_link" passed to lookupTransform ... does not exist``
     - The bag or driver is not publishing a ``base_link`` frame, or the
       launch ``mola_tf_base_link`` does not match the one in ``/tf``.
   * - LO starts but ``/tf`` is empty, or the map is not visible in RViz2
     - ``publish_localization_following_rep105:=False`` was not set while no
       external odometry is running. The launch waits for an
       ``odom -> base_link`` that never arrives; recent versions fall back to
       ``map -> base_link`` after a few seconds (bridge parameter
       ``rep105_missing_odom_fallback_timeout``), older ones publish nothing.
       Set ``publish_localization_following_rep105:=False`` when there is no
       odometry source.
   * - Smoother is set, but ``map -> odom`` appears instead of
       ``map -> base_link``
     - The launch default is ``publish_localization_following_rep105:=True``
       for any estimator. Set it to ``False`` to publish ``map -> base_link``.
       To keep REP-105 with the smoother, see the external odometry recipe in
       :ref:`ROS 2 configurations <mola_ros2_cookbook>`.
   * - Namespaced bag silently ignored on ``/tf``
     - Older ``mola_input_rosbag2`` hardcoded ``/tf``. Update the package and
       set ``MOLA_TF_TOPIC`` and ``MOLA_TF_STATIC_TOPIC``.
   * - External odometry is fused, but ``map -> odom`` points at the wrong
       frame
     - The smoother keys each odometry source by its **sensor label**, and
       the ``map -> odom`` child frame must equal the REP-105 odom frame the
       external driver publishes. Either set the smoother's
       ``map_to_odom_child_frame`` to that frame, or set
       ``MOLA_ODOM_SENSOR_LABEL`` to it.
   * - Smoother converges slowly to the geo-reference
     - GNSS factors only constrain ``enu -> map`` once the vehicle has moved
       non-trivially. Drive at least a few meters.

The full matrix of live-node, namespaced, geo-referenced and
external-odometry configurations, with complete launch lines, is in
:ref:`ROS 2 configurations <mola_ros2_cookbook>`.


Offline replay (``--offline-replay``)
--------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Symptom
     - Most common cause
   * - ``mola-cli`` stops at startup: ``Offline replay mode ... needs every
       data source to be an offline dataset (mola::OfflineDatasetSource)``
     - The system has a source that cannot be replayed this way: a sensor
       driver, the ROS 2 bridge (also when it only publishes the outputs), the
       Ouster input (also on a recording), or the video and EuRoC inputs. See
       which sources work in :ref:`mola_cli_offline_replay`.
   * - The replay stops at once: ``Using the OfflineDatasetSource API in this
       class requires setting 'read_all_first' to 'true'``
     - A rawlog source read from disk as needed. Set ``read_all_first: true``,
       or ``MOLA_INPUT_RAWLOG_READ_ALL_FIRST=true`` with the MOLA-LO launch
       files.
   * - The log says ``Offline replay done``, but ``mola-cli`` keeps running
     - As in timed playback, ``mola-cli`` only quits at the end of the dataset
       if the source has ``quit_mola_app_on_dataset_end: true``. With the
       MOLA-LO launch files, set ``MOLA_QUIT_ON_DATASET_END=true``, e.g. for
       headless runs.
   * - Dragging the slider of the dataset panel does nothing
     - Seeking is not supported in this mode. Pause and the playback rate
       (used as a speed limit) work.


Results that look fine but are not
-----------------------------------

Two checks worth making before trusting any error number:

- **Read the run summary.** ``Run totals: registrations=N no_motion_model=K
  icp_rejected=M``. By default, the first five scans count as ``no_motion_model``. A larger
  value means part of the trajectory was registered from a standstill guess with no motion
  prior at all, whatever the error metric says.
- **Confirm the estimate spans the whole ground truth.** A run that stopped
  early can score very well on any alignment-based metric.
