Results of MOLA-LO with LiDAR data only (no IMU), as published in :cite:`blanco2025mola_lo`,
next to KISS-ICP run on the same data. They come from the version and configuration used
in the paper, which may differ from this profile's. ATE: absolute trajectory error (RMSE). Smaller is better.
"3D-NDT" uses the ``lidar3d-ndt.yaml`` pipeline; "+ loop closure" is the offline loop
closure post-processing of the default MOLA-LO map.

.. list-table::
   :header-rows: 1

   * - Method
     - ATE
     - Time per scan
   * - MOLA-LO
     - 22.1 m
     - 23 ms
   * - MOLA-LO (3D-NDT)
     - 12.3 m
     - 88 ms
   * - MOLA-LO + loop closure
     - 2.38 m
     - 50 ms
   * - KISS-ICP
     - 21.2 m
     - 24 ms
