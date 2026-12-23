.. _tutorial-mapless-georef-mvsim:

=========================================================================================
Map-less geo-referenced localization with a low-cost GNSS (MVSim demo)
=========================================================================================

This tutorial shows how MOLA gives a vehicle a pose that is **smooth and locally precise**
(centimeters per meter traveled, from the LiDAR odometry) and **globally as accurate as its
GNSS receiver allows**, from a **consumer GNSS receiver without RTK**, and **without any prior
map**: the
:ref:`state estimation smoother <mola_sta_est_smoother>` fuses LiDAR odometry, wheel odometry and the
GNSS fixes, and estimates online where the vehicle trajectory is on Earth.

Everything runs in the `MVSim <https://mvsimulator.readthedocs.io/>`_ simulator, so you can
reproduce it on any computer, compare every estimate against the ground truth, and change
the sensor errors at will. The simulated world is a **real place**: a 700x610 m area of
olive and almond groves, farmhouses and farm roads near Velez-Rubio (Almeria, Spain), built
from the Spanish National Geographic Institute (IGN) LiDAR and orthophotos, so the
geo-referenced results can be checked on any web map.

In the 10-minute simulated drive of this tutorial, the raw GNSS fixes are off by 2.5 m (median)
and the displacement between fixes 10 m apart by 1 m. The MOLA geo-referenced pose converges
in 9 s, and it is off by 2.2 m, which is the slowly varying part of the GNSS error that no
filtering can remove, while its displacements over 10 m are within 10 cm, without any map.

|

1. The idea
--------------------------------

Each sensor of the vehicle fails in its own way:

- **LiDAR odometry** (MOLA-LO) tracks the motion with centimeter precision over tens of meters,
  but, as any odometry, it drifts slowly (a fraction of a percent of the distance), and it
  only tells where the vehicle is with respect to where it started.
- **Wheel odometry** is always available, but its scale and heading errors (worn tires,
  wheel slip) quickly add up.
- A **consumer GNSS receiver** (no RTK, no corrections) gives absolute positions, but with
  errors of meters that change *slowly*: atmospheric delays, satellite geometry and multipath
  make the error wander over minutes. Its fixes are not usable to steer a vehicle along a
  farm track, and averaging a few of them does not remove such a slowly varying error.

MOLA keeps the trajectory in a local ``map`` frame, with the shape given by the LiDAR
odometry, and estimates the transformation from that frame to the Earth
(:math:`T_{\text{enu}}^{\text{map}}`, a local East-North-Up frame) from the GNSS fixes. The
odometry decides the shape of the trajectory over tens of meters, and the GNSS its position
and orientation on Earth over hundreds of meters, where the odometry drift becomes larger
than the GNSS error. The geo-referenced pose (``map`` pose composed with that
transformation) is then smooth, and its global error is the slowly varying part of the GNSS
error, without the noise of each fix. Nothing in this requires a map of the place: the LiDAR
odometry local map follows the vehicle and old points are dropped.

|

2. The simulated world
--------------------------------

The world (``demo_farmland`` in MVSim) was generated from public data with a script included
in MVSim, which can be adapted to other places in Spain:

- **Terrain**: 1 m elevation model from the PNOA-LiDAR ground points (about 50 m of height
  difference across the area).
- **Ground texture**: the PNOA orthophoto (0.25 m per pixel), resampled to 0.1 m with sharp road edges,
  plus a fine soil texture for close views.
- **Trees**: ~5000 olive and almond trees at their real positions, with the heights measured
  by the LiDAR survey.
- **Buildings**: the Spanish Cadastre footprints, with LiDAR heights and their real roofs.
- **Roads**: a graph of the drivable roads and tracks, with their junctions (OpenStreetMap
  plus lanes traced on the orthophoto), for future autonomous driving experiments.

.. image:: https://mrpt.github.io/docs-assets/mola/tutorial-mapless-georef-route.webp
   :width: 100%
   :alt: The loop driven by the vehicle over the PNOA orthophoto of the simulated area, with the
         ground truth, the low-cost GNSS fixes and the MOLA geo-referenced pose

The loop over the orthophoto: ground truth (green), low-cost GNSS fixes (red) and the MOLA
geo-referenced pose (blue). At this scale, all of them overlap: their differences are meters.

A pickup truck drives unattended along a 1.1 km loop of farm roads at 4 m/s (14 km/h). Its
sensors:

.. list-table::
   :header-rows: 1
   :widths: 25 20 55

   * - Topic
     - Type
     - Sensor
   * - ``/lidar1_points``
     - ``sensor_msgs/PointCloud2``
     - 64-ring 3D LiDAR on the roof, 10 Hz.
   * - ``/imu1``
     - ``sensor_msgs/Imu``
     - IMU at the LiDAR, 100 Hz (motion prediction for the LiDAR odometry).
   * - ``/odom``
     - ``nav_msgs/Odometry``
     - Wheel odometry, with a 2 % distance error and a 3 % turn error.
   * - ``/gps1``
     - ``sensor_msgs/NavSatFix``
     - **Low-cost GNSS** at 1 Hz: 0.5 m white noise **plus 2 m of time-correlated error**
       (first-order Gauss-Markov per axis, 120 s correlation time). Its covariance reports
       the total, 2.06 m (1-sigma per axis).
   * - ``/gps_ground_truth``
     - ``sensor_msgs/NavSatFix``
     - An ideal GNSS receiver at the vehicle origin, only to compare the estimates.

|

3. Running it
--------------------------------

Install MOLA (see :ref:`installing`), MVSim and the Foxglove bridge (this demo needs MVSim newer than
2.3.3 and MOLA newer than 3.8.0, or both built from source):

.. code-block:: bash

    sudo apt install ros-${ROS_DISTRO}-mola-lidar-odometry ros-${ROS_DISTRO}-mola-state-estimation \
      ros-${ROS_DISTRO}-mvsim ros-${ROS_DISTRO}-foxglove-bridge

Then, in three terminals:

.. tab-set::

    .. tab-item:: #1: Simulator
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_farmland.launch.py do_fake_localization:=False

        The first time, MVSim downloads the world (20 MB).

    .. tab-item:: #2: MOLA

        .. code-block:: bash

            MOLA_INCREMENTAL_MAP_MAX_SIZE=80 \
            MOLA_REL_POSE_INCR_SIGMA_LIN=0.005 \
            MOLA_REL_POSE_INCR_SIGMA_ANG=0.0005 \
            MOLA_NAVSTATE_GNSS_BIAS_LABELS=gps \
            MOLA_NAVSTATE_GNSS_BIAS_SIGMA_XY=2.0 \
            MOLA_NAVSTATE_GNSS_BIAS_TIME_CONSTANT=120 \
            MOLA_NAVSTATE_GNSS_BIAS_WHITE_SIGMA_XY=1.0 \
            MOLA_SE_CONVERGENCE_POS_SIGMA=3.0 \
            MOLA_SE_GEOREF_TRACK_AFTER_CONVERGENCE=true \
            MOLA_NAVSTATE_SIGMA_INTEGRATOR_POS=0.1 \
            MOLA_NAVSTATE_SIGMA_INTEGRATOR_ANG=0.1 \
            MOLA_ODOM_AS_ROBOT_POSE_OBS=false \
            MOLA_ODOM_MOTION_MODEL_A1=0.15 \
            MOLA_ODOM_MOTION_MODEL_A4=0.3 \
            MOLA_ODOM_OUT_OF_PLANE_STD_Z=0.05 \
            MOLA_ODOM_OUT_OF_PLANE_STD_ROLL_PITCH=0.03 \
            MOLA_PUBLISH_MAP_TO_ODOM_TF=true \
            MOLA_MAP_TO_ODOM_FRAME=odom_wheels \
            MOLA_MAP_TO_ODOM_CHILD_FRAME=odom \
            MOLA_MAP_TO_ODOM_EXTRA_FRAMES=lidar_odom \
            ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
              mola_lo_pipeline:=$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry/pipelines/lidar3d-gicp-dual-cells.yaml \
              lidar_topic_name:=/lidar1_points \
              imu_topic_name:=/imu1 use_imu_for_lio:=True \
              odom_topic_name:=/odom \
              use_state_estimator:=True \
              gnss_mode:=live_georef gnss_topic_name:=/gps1 \
              mola_lo_reference_frame:=lidar_odom \
              publish_localization_following_rep105:=True \
              localization_publish_tf_source:=state_estimation/map_odom

    .. tab-item:: #3: Visualization

        .. code-block:: bash

            ros2 launch foxglove_bridge foxglove_bridge_launch.xml

        Open `Foxglove <https://foxglove.dev/>`_, connect to ``ws://localhost:8765``, and import
        this layout: :download:`foxglove-mola-georef-mvsim.json <foxglove-mola-georef-mvsim.json>`.

What each part of the MOLA command does:

- ``ros2-lidar-odometry.launch.py`` with ``use_state_estimator:=True`` runs MOLA-LO and the
  :ref:`smoother <mola_sta_est_smoother>` together, and ``gnss_mode:=live_georef`` makes the
  smoother estimate the geo-reference online from ``/gps1``, with no map. The
  ``lidar3d-gicp-dual-cells`` pipeline is the one with the lowest drift on this world.
- ``MOLA_INCREMENTAL_MAP_MAX_SIZE=80``: the LiDAR odometry local map only keeps 80 m around
  the vehicle. When the vehicle comes back to a place, the points it left there carry the
  odometry drift since then (meters, after a lap), and registering the new scans against
  them would make the odometry jump: it is better to forget them, since the GNSS is what
  keeps the global consistency here.
- ``MOLA_REL_POSE_INCR_SIGMA_*``: how much each LiDAR odometry increment (one per scan) may
  bend: 5 mm and 0.0005 rad. This sets the balance between the LiDAR odometry, which wins
  over tens of meters, and the GNSS, which wins over hundreds.
- ``MOLA_NAVSTATE_GNSS_BIAS_*``: the GNSS error is modeled as it is, a slowly varying bias
  (2 m, 120 s correlation time, estimated as extra states) plus fast noise (1 m). Without it,
  the smoother would take every fix as independent, become overconfident after a few tens
  of fixes, and report sub-meter sigmas while the real error is meters.
- ``MOLA_SE_CONVERGENCE_POS_SIGMA``: the geo-reference is published once its 1-sigma
  position uncertainty is below 3 m, and keeps being updated afterwards
  (``MOLA_SE_GEOREF_TRACK_AFTER_CONVERGENCE``).
- ``MOLA_NAVSTATE_SIGMA_INTEGRATOR_*``: how tightly the velocity of the vehicle is tied to its
  poses (1.0 by default). Tighter, the velocity used to predict the pose between scans is
  better, and the published pose has half as many jumps of more than 5 cm.
- ``MOLA_ODOM_*``: the wheel odometry enters with its own motion model, deliberately loose
  (15 % of the distance traveled, 30 % of the turned angle), so its scale and heading errors
  do not bias the LiDAR odometry. It still bridges the time between LiDAR scans and, being
  planar, keeps the vertical from drifting on slopes (``_OUT_OF_PLANE_*`` let it disagree with
  the LiDAR on bumps).
- ``MOLA_PUBLISH_MAP_TO_ODOM_TF`` and ``MOLA_MAP_TO_ODOM_*``: the transformation
  ``map -> odom`` is published to ``/tf`` (REP-105), so that ``map -> odom -> base_link`` is
  complete with the ``odom -> base_link`` of the wheel odometry published by MVSim.
  ``MOLA_MAP_TO_ODOM_EXTRA_FRAMES=lidar_odom`` also publishes ``map -> lidar_odom``, the frame
  of the LiDAR odometry local map (``/lidar_odometry/localmap_points``), to draw it.

The outputs:

- ``/state_estimation/geo_fix`` (``sensor_msgs/NavSatFix``): the fused vehicle position
  (latitude, longitude, height) with its covariance in East-North-Up, once the geo-reference
  has converged. ``/state_estimation/geo_pose`` (``geographic_msgs/GeoPoseStamped``) has the
  same, plus the vehicle orientation.
- ``/state_estimation/pose`` (``nav_msgs/Odometry``): the fused vehicle pose in the ``map``
  frame.
- ``/tf`` and ``/tf_static``: ``map -> odom``, and ``enu -> map`` (the geo-reference).
- ``/state_estimator/geo_ref_metadata`` (``mrpt_nav_interfaces/GeoreferencingMetadata``): the
  geo-reference itself, datum and :math:`T_{\text{enu}}^{\text{map}}`.

|

4. What to expect
--------------------------------

Once MOLA is running, the vehicle needs to move a few tens of meters before the smoother can
tell which way the ``map`` frame points on Earth: the geo-reference converges after
**9 s** (its position sigma is then 1.6 m), and ``/state_estimation/geo_fix`` starts being
published. In Foxglove, the map panel then shows the three tracks: the raw GNSS fixes (red),
the MOLA geo-referenced pose (blue) and the ground truth (green).

These are the results of a 10-minute run (two laps, 2.4 km), against the ground truth:

.. list-table::
   :header-rows: 1
   :widths: 34 22 22 22

   * -
     - Low-cost GNSS fixes
     - LiDAR odometry alone
     - MOLA (fused)
   * - Global horizontal error (median / 95 %)
     - 2.49 m / 5.5 m
     - not geo-referenced
     - **2.21 m / 4.4 m**
   * - Error of the displacement over 10 m (median)
     - 0.98 m
     - 4 cm
     - **10 cm**
   * - Error of the displacement over 100 m (median)
     - 1.88 m
     - 0.52 m
     - **0.63 m**

The local errors of MOLA are those of its real-time pose in the ``map`` frame
(``/state_estimation/pose``); the geo-referenced one (``geo_fix``) also follows the updates of
the geo-reference, and its displacement error over 10 m is 14 cm. The LiDAR odometry alone is
locally the most precise, but it drifts (11 m at most over the run) and it does not know where
on Earth it is.

.. image:: https://mrpt.github.io/docs-assets/mola/tutorial-mapless-georef-errors.webp
   :width: 100%
   :alt: Horizontal error vs time of the raw GNSS fixes and of the MOLA geo-referenced pose

The raw fixes (red) carry both kinds of GNSS error. The MOLA geo-referenced pose (blue) keeps
only the slowly varying one (dashed: the 30 s average of the GNSS error): the noise is gone,
and what is left is the part of the error that changes over minutes, which no filter can
separate from the true position within a few minutes. That is the global accuracy *the GNSS
allows*. A better receiver (or a longer correlation time of its
errors, with more time to average them) lowers the dashed line, and MOLA follows it.

The shaded band is the 95 % uncertainty that MOLA reports with each ``geo_fix``. It brackets
the actual error most of the time; around minute 4 the slowly varying GNSS error of this run
reaches about 5 m (2.5 sigma of the simulated process) and goes over it.

.. image:: https://mrpt.github.io/docs-assets/mola/tutorial-mapless-georef-zoom.webp
   :width: 75%
   :align: center
   :alt: Close-up of 30 s of the trajectory: ground truth, GNSS fixes and MOLA geo-referenced pose

Locally, the difference is large. In this close-up of 30 s, the GNSS fixes wander around the
road, while the MOLA pose keeps the shape of the trajectory, displaced from the truth by the
slowly varying GNSS error of that moment.

|

5. Things to try
--------------------------------

- **A worse (or better) GNSS**: the GNSS errors of the simulator are set with environment
  variables, before launching it (terminal #1), e.g. 5 m of correlated error that changes
  over 10 minutes:

  .. code-block:: bash

      MVSIM_GNSS_CORRELATED_STD=5.0 MVSIM_GNSS_CORRELATED_TIME=600 \
        ros2 launch mvsim demo_farmland.launch.py do_fake_localization:=False

  ``MVSIM_GNSS_WHITE_STD`` sets the white noise, and ``MVSIM_ODOM_X_MULTIPLIER`` /
  ``MVSIM_ODOM_YAW_MULTIPLIER`` the wheel odometry errors (1.02 and 0.97 by default). Remember
  to tell MOLA about a different GNSS too (``MOLA_NAVSTATE_GNSS_BIAS_*``). The local precision
  does not change; the global error follows the slowly varying part of the GNSS error.
- **Another run**: ``MVSIM_RANDOM_SEED=2`` gives other GNSS errors (``1`` by default).
- **Pick where to go**: instead of the fixed loop, the vehicle can drive itself along the roads
  to the goals you click in Foxglove, with the route planner, A* planner and path follower of
  `mrpt_navigation <https://github.com/mrpt-ros-pkg/mrpt_navigation>`_ (newer than 2.10.1, or
  built from source), localized by MOLA alone (no ground truth). Start the simulator in
  terminal #1 with ``MVSIM_DEMO_TRAJECTORY=0``, MOLA as in terminal #2, and the navigation in a
  fourth terminal:

  .. code-block:: bash

      # Terminal #1:
      MVSIM_DEMO_TRAJECTORY=0 ros2 launch mvsim demo_farmland.launch.py do_fake_localization:=False
      # Terminal #4:
      ros2 launch mrpt_tutorials demo_route_planner_mvsim_farmland.launch.py

  First, drive the vehicle by hand some 25 m along the road (click on the MVSim window, keys
  ``w/s/a/d``): MOLA needs that much motion to estimate the azimuth from the GNSS alone, and then
  publishes the geo-reference (``Published estimated geo-reference`` in its log). The road graph
  of the world (``demo_farmland_roads.geojson`` in mvsim, in longitude/latitude) is placed with it
  in the leveled ``enu`` frame, and appears in yellow. Then, in the 3D panel of Foxglove, pick the
  "Publish pose" tool and click on a road. The route follows the road graph, in the right lane,
  and the vehicle turns around with a three-point turn if needed.

  The vehicle drives where MOLA believes it is, so its lane keeping is as good as the global
  estimate: with this low-cost GNSS, 1.3 to 2.4 m off its lane (median, three runs), so it often
  drives on the shoulder or in the other lane. Lane-level driving needs a better GNSS (e.g. RTK), a
  map, or a road detector: with any detector publishing road center points
  (``road_center_topic:=``), the route planner aligns the road graph with what the camera sees, and
  the lane error drops to 0.5-0.65 m (median, three runs). ``lidar_obstacles:=True`` also makes the
  vehicle avoid, or stop in front of, what its LiDAR sees (best with the road detector: meters of
  localization error may otherwise stop it in front of the trees beside the road).
- **Drive yourself**: with ``MVSIM_DEMO_TRAJECTORY=0`` and without the navigation above, click on
  the MVSim window and drive with the keys ``w/s/a/d``, or with a gamepad.
- **Without LiDAR**: the same smoother with only wheel odometry and GNSS, see
  :ref:`tutorial-wheels-imu-gnss-fusion`.

|

6. On your own vehicle
--------------------------------

The command of terminal #2 works for any vehicle with a 3D LiDAR, an IMU, wheel odometry and
a GNSS receiver: change the topic names, and check:

- The **GNSS covariance** must be honest: it is the weight of each fix. Many receivers report
  sigmas well below their real error when not in RTK; republish their fixes with realistic
  ones if needed (see :ref:`geo-referencing <geo-referencing>`).
- The **antenna position** (lever arm) comes from ``/tf``, from ``base_link`` to the GNSS
  ``frame_id``.
- ``MOLA_ODOM_OUT_OF_PLANE_STD_Z`` / ``_ROLL_PITCH`` let the wheel odometry disagree with the
  LiDAR on slopes and bumps; on flat floors they can be left at zero.
- For an outdoor vehicle without wheel odometry, drop ``odom_topic_name`` and the
  ``MOLA_MAP_TO_ODOM_*`` and ``MOLA_ODOM_*`` variables, and use
  ``localization_publish_tf_source:=state_estimation publish_localization_following_rep105:=False``.
  Expect more vertical drift: here, the planar wheel odometry is what keeps the height of the
  LiDAR odometry in check (the GNSS height is too noisy for it).

More details on geo-referencing in MOLA: :ref:`geo-referencing`.
