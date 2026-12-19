Results of MOLA-LO with LiDAR data only (no IMU), as published in :cite:`blanco2025mola_lo`,
next to KISS-ICP run on the same data. They come from the version and configuration used
in the paper, which may differ from this profile's. ATE: absolute trajectory error (RMSE). Smaller is better.
"3D-NDT" uses the ``lidar3d-ndt.yaml`` pipeline; "+ loop closure" is the offline loop
closure post-processing of the default MOLA-LO map, using GNSS.

.. list-table::
   :header-rows: 1

   * - Sequence
     - MOLA-LO
     - MOLA-LO (3D-NDT)
     - MOLA-LO + loop closure
     - KISS-ICP
   * - KAIST01
     - 10.23 m
     - 8.77 m
     - 2.42 m
     - 13.36 m
   * - KAIST02
     - 10.51 m
     - 7.44 m
     - 2.13 m
     - 11.76 m
   * - KAIST03
     - 10.79 m
     - 7.79 m
     - 1.93 m
     - 12.32 m
   * - DCC01
     - 10.90 m
     - 9.20 m
     - 5.14 m
     - 12.56 m
   * - DCC02
     - 9.48 m
     - 6.74 m
     - 4.21 m
     - 10.13 m
   * - DCC03
     - 8.74 m
     - 6.83 m
     - 1.90 m
     - 10.54 m
   * - Riverside01
     - 38.05 m
     - 24.91 m
     - 3.98 m
     - 41.50 m
   * - Riverside02
     - 32.89 m
     - 21.51 m
     - 2.92 m
     - 35.96 m
   * - Riverside03
     - 30.27 m
     - 20.30 m
     - 3.56 m
     - 29.32 m
   * - Sejong01
     - 429.76 m
     - 317.56 m
     - 36.64 m
     - 373.53 m
   * - Sejong02
     - 455.47 m
     - 337.94 m
     - 41.90 m
     - 417.26 m
   * - Sejong03
     - 333.63 m
     - 199.25 m
     - 26.55 m
     - 344.05 m

MOLA-LO took 24 ms per scan (39 ms with 3D-NDT), and KISS-ICP 23 ms.
