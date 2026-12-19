Results of MOLA-LO with LiDAR data only (no IMU), as published in :cite:`blanco2025mola_lo`,
next to KISS-ICP run on the same data. They come from the version and configuration used
in the paper, which may differ from this profile's. RTE: KITTI relative translational error. Smaller is better.

.. list-table::
   :header-rows: 1

   * - Sequences
     - Metric
     - MOLA-LO
     - KISS-ICP
   * - 00-10 (public ground truth)
     - Average RTE
     - 0.55 %
     - 0.55 %
   * - 11-21 (online leaderboard)
     - Average RTE
     - 0.62 %
     - 0.61 %
   * - All
     - Time per scan
     - 23 ms
     - 13 ms

Per-sequence RTE, RRE and ATE are in the paper.
