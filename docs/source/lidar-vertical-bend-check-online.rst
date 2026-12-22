:html_title: LiDAR vertical drift: beam elevation check and calibration online
:og:description: Does your LiDAR odometry or map bend up or down over distance? Upload a ROS bag of a short drive with an IMU and get the elevation offset shared by all the beams of your LiDAR, its uncertainty, and a correction file. No target and no ground truth needed.
:og:image: https://mrpt.github.io/docs-assets/mola/social/lidar-vertical-bend-check-online.jpg
:og:image:alt: LiDAR vertical bend check online with MOLA cloud

.. meta::
   :description: Find out why LiDAR odometry drifts vertically: measure the beam elevation offset of a spinning LiDAR online from a ROS bag of a short drive with an IMU, and get a correction file.

.. _lidar-vertical-bend-check-online:

==============================================
LiDAR vertical bend check online
==============================================

.. raw:: html

   <div class="mc-hero">
     <div>
       <p class="mc-eyebrow">MOLA cloud &middot; online tool</p>
       <p class="mc-lead">Does your LiDAR odometry climb or sink on level ground? An error of a
         tenth of a degree in the elevation of the laser beams is enough to bend a whole map into
         a bowl or a dome. Upload a short drive with an IMU and get the elevation offset of your
         LiDAR, its uncertainty, and a file that corrects it.</p>
       <p class="mc-actions">
         <a class="mola-btn mola-btn-primary" href="https://app.mola-slam.org">Check your LiDAR online</a>
         <a class="mola-btn mc-btn-outline" href="#why-lidar-maps-bend">Why maps bend</a>
       </p>
       <p class="mc-note">Sign in with GitHub or an email address.</p>
     </div>
     <figure class="mc-hero-art">
       <img src="https://mrpt.github.io/docs-assets/mola/lidar-vertical-bend-overview.webp" alt="Illustration: the LiDAR map of a level street curls upward, away from the true level path" width="640" height="400">
       <figcaption>Illustration, greatly exaggerated: the map of a level street (orange) built with
         an elevation error bends away from the true path (blue).</figcaption>
     </figure>
   </div>

   <ul class="mc-facts">
     <li><strong>Input</strong>A ROS 2 bag (MCAP) or a ROS 1 bag of a drive of 100 m or more</li>
     <li><strong>Sensors</strong>One spinning LiDAR and any IMU on the same vehicle</li>
     <li><strong>Output</strong>The elevation correction in degrees, with its 1σ and a verdict</li>
     <li><strong>Not needed</strong>Calibration target, ground truth or GNSS</li>
   </ul>


.. _why-lidar-maps-bend:

Why LiDAR maps bend
=====================

If the elevation angle that a LiDAR reports for its beams is too high by a small constant, flat
ground looks like a shallow cone around the sensor. Matching each new cone to the map tips the
vehicle a little, always in the same direction, and the tilt grows with the distance traveled.

.. raw:: html

   <figure class="mc-figure">
     <img src="https://mrpt.github.io/docs-assets/mola/lidar-vertical-bend-mechanism.webp" alt="Three steps: flat ground is measured as a cone; the next scan is tipped to fit the map; the tilt adds up and a level drive is mapped as a bowl" width="1600" height="1100" loading="lazy">
     <figcaption>How a tiny angle error bends a map. Angles are greatly exaggerated.</figcaption>
   </figure>

This is easy to mistake for ordinary drift of the odometry, but it is different:

- **It follows the sensor, not the software.** On each LiDAR of the table below, five open-source
  LiDAR-inertial odometry methods bend the same way.
- **Loop closure does not reveal it**, since the bent map agrees with itself at every revisit.
- **It is a property of each unit, not of the model.** Two LiDARs of the same model can need
  corrections of opposite sign.

Gravity does reveal it. An accelerometer always knows where down is, so the tilt of the
trajectory against gravity can be measured, and with it the elevation offset that causes it.


How it works
=============

.. raw:: html

   <ol class="mc-steps">
     <li><strong>Record a drive</strong>At least 100 m, better 150 m or more, with turns in both
       directions and some structure around.</li>
     <li><strong>Upload and pick the sensors</strong>Choose the LiDAR and the IMU, among those
       found in the recording.</li>
     <li><strong>Choose a window</strong>From 1 to 10 minutes of the recording.</li>
     <li><strong>Read the result</strong>The correction to apply, how sure it is, and the file
       that applies it.</li>
   </ol>

The job runs LiDAR odometry twice, with two different elevation corrections, and measures how much
each trajectory bends against the accelerometer. The bend is linear in the correction, so the line
through both runs gives the correction with no bend at all. The IMU is only the gravity reference:
it never enters the odometry.

Every result has one of three verdicts:

- **Determined**: enough driving, and an uncertainty of 0.1° or less. If the correction is within
  two standard deviations of zero, the job says that nothing needs to be applied.
- **Not enough driving**: the value is only an estimate. Record a longer drive.
- **Inconsistent**: the measurement contradicts itself, for example if both halves of the drive
  disagree. The report gives the reason.


What a correction changes
===========================

.. raw:: html

   <figure class="mc-figure">
     <img src="https://mrpt.github.io/docs-assets/mola/lidar-vertical-bend-before-after.webp" alt="Height error of five odometry methods along a 1.8 km drive: up to 3 m with the original recording, close to zero for four of them after correcting the beam elevations by 0.24 degrees" width="1600" height="960" loading="lazy">
     <figcaption>Height error of five odometry methods on one drive of the MCD dataset, with the
       original recording (orange) and after correcting the beam elevations (blue).</figcaption>
   </figure>

The figure is from our study of this effect on public datasets, `The Bend Is in the Data
<https://arxiv.org/abs/2612.28101>`_ (preprint). There, the corrections halved the vertical error on the
test sequences. This is one strong case, not the typical one.

The study found these corrections, from five LiDAR-inertial odometry methods on each LiDAR:

.. list-table::
   :header-rows: 1
   :widths: 40 35 25

   * - Dataset
     - LiDAR
     - Correction
   * - Odyssey, car
     - Ouster OS1-128
     - +0.101 ± 0.010°
   * - VBR, car
     - Ouster OS1-64
     - −0.084 ± 0.009°
   * - VBR, backpack
     - Ouster OS0-128
     - +0.122 ± 0.041°
   * - GrandTour, legged robot
     - Hesai XT32
     - −0.075 ± 0.056°
   * - Newer College 2020, hand-held
     - Ouster OS1-64
     - −0.110 ± 0.040°
   * - FoMo, off-road vehicle
     - RoboSense Ruby Plus
     - −0.114 ± 0.016°
   * - MCD, ATV
     - Ouster OS1-128
     - −0.238 ± 0.012°
   * - KITTI, raw recordings
     - Velodyne HDL-64E
     - +0.202 ± 0.014°

A correction is what must be **added to the reported elevation** of every point. KITTI is the known
case: the usual loaders of its odometry benchmark already add 0.205° or 0.22°. Each value belongs
to one physical sensor: do not reuse it for another LiDAR of the same model, measure yours.


How to apply the correction
=============================

- **In MOLA LiDAR odometry:** the job gives you ``beam_correction.yaml``. Load it with
  ``MOLA_LO_OBS_PREFILTER_PIPELINE_FILE=beam_correction.yaml``.
- **In any MOLA data source:** set the value as ``d_elevation_deg``. See
  :ref:`LiDAR beam elevation correction <lidar_beam_correction>`.
- **In any other SLAM package:** write a corrected copy of your recording with the open-source tool
  `lidar_bag_correction <https://github.com/MOLAorg/lidar_bag_correction>`_.

It is not an extrinsic calibration: it opens or closes the cone of the beams, and does not change
the pose of the LiDAR on the vehicle.


Recording tips
================

- **Drive 150 m or more**, with turns in both directions. A car does it in a minute, a slow robot
  needs a few.
- **Drive near structure**: buildings, walls or trees. Slopes are fine.
- **Warm up the IMU.** Right after power-on its tilt reading drifts for several minutes, most of all
  in an IMU inside the LiDAR. Power the sensors on about ten minutes before the drive, or start
  the window later.
- **Record** ``/tf_static`` with the orientation of the IMU relative to the LiDAR, and point clouds with
  their ``ring`` field, which most drivers of spinning LiDARs publish.


MOLA cloud tokens
===================

A job costs 5 tokens. Free MOLA cloud accounts get 10 tokens a month, and every
:ref:`MOLA Pro <pricing>` license includes a Pro account for the organization with 100 tokens a
month.


Frequently asked questions
============================

Is this the cause of all vertical drift in LiDAR SLAM?
  No. Scenes with little structure, wrong extrinsics or poor time synchronization also cause drift. This
  check tells you if the beam elevations are to blame, and by how much.

Where does the offset come from?
  The check measures the offset that removes the bend, not its origin. The angle tables of the
  sensor, a range bias or the driver could all cause it.

Which LiDARs can I check?
  Spinning LiDARs recorded as ``sensor_msgs/PointCloud2`` with a ``ring`` field. Solid-state and
  non-repetitive LiDARs do not have fixed beam elevations, so one angle does not describe them.

Can I use the IMU inside my LiDAR?
  Yes, if it is warm and ``/tf_static`` gives its orientation. The job warns you if its
  reading looks like that of an IMU that is still warming up.

I already apply a correction. Can I verify it?
  Yes. Give it as the correction to verify, and the job tells what remains.

Which formats can I upload?
  A ROS 2 bag as MCAP, or as a zip with a ``rosbag2`` folder, and a ROS 1 bag, or a zip with the
  split ROS 1 bags of one recording.

Where is my data processed?
  On our server in Spain (EU). Each job runs in an isolated container with no network access.


.. raw:: html

   <div class="mc-cta">
     <div>
       <p class="mc-cta-title">Is your LiDAR bending your maps?</p>
       <p class="mc-cta-sub">Upload a short drive and find out, with the correction to apply.</p>
     </div>
     <a class="mola-btn mc-btn-inverse" href="https://app.mola-slam.org">Open MOLA cloud</a>
   </div>

   <div class="mc-related">
     <a href="multi-lidar-calibration-online.html"><strong>Multi-LiDAR calibration and time sync</strong><span>Calibrate LiDAR to LiDAR and sync every sensor, from a few minutes of driving.</span></a>
     <a href="rosbag-to-point-cloud-map.html"><strong>ROS bag to 3D map</strong><span>Upload a LiDAR recording and get a point cloud map with LiDAR SLAM.</span></a>
   </div>
