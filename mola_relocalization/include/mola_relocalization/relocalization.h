/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/
/**
 * @file   relocalization.h
 * @brief  Algorithms for localization starting with large uncertainty.
 * @author Jose Luis Blanco Claraco
 * @date   Apr 2, 2024
 */
#pragma once

#include <mola_pose_list/HashedSetSE3.h>
#include <mp2p_icp/ICP.h>
#include <mp2p_icp/Parameters.h>
#include <mp2p_icp/metricmap.h>
#include <mrpt/maps/CPointsMap.h>
#include <mrpt/math/TPose2D.h>
#include <mrpt/math/TPose3D.h>
#include <mrpt/obs/CSensoryFrame.h>
#include <mrpt/poses/CPosePDFGrid.h>

#include <map>

/// RelocalizationICP_SE2 returns candidates with their quality, and
/// select_relocalization_candidate() exists:
#define MOLA_RELOCALIZATION_HAS_CANDIDATES 1

/// RelocalizationICP_SE2::Input has abort_requested, and Output has aborted:
#define MOLA_RELOCALIZATION_HAS_ABORT 1

/// search_scan_in_map() exists:
#define MOLA_RELOCALIZATION_HAS_SCAN_SEARCH 1
#include <optional>
#include <vector>

namespace mola
{
/** Takes a global metric map, an observation, and a SE(2) ROI, and evaluates
 * the likelihood of the observation in a regular SE(2) lattice.
 *
 * This is based on mrpt maps observationLikelihood() evaluation, so the main
 * parameters that determine the way likelihood is computed must be defined
 * on before hand within each of the metric map layers of the input reference
 * map.
 *
 * At present this algorithm is useful for these sensor/map types:
 * - observations: pointclouds/2d_scan, reference_map: 2D gridmap
 * - observations: pointclouds, reference_map: pointclouds
 *
 * \todo Implement likelihood of observations GNSS datum within georeferenced
 *       maps.
 *
 * \ingroup mola_relocalization_grp
 */
struct RelocalizationLikelihood_SE2
{
  struct Input
  {
    mp2p_icp::metric_map_t   reference_map;
    mrpt::obs::CSensoryFrame observations;
    mrpt::math::TPose2D      corner_min, corner_max;
    double                   resolution_xy  = 0.5;
    double                   resolution_phi = mrpt::DEG2RAD(30.0);

    Input() = default;
  };

  struct Output
  {
    mrpt::poses::CPosePDFGrid likelihood_grid;
    double                    time_cost          = .0;  //!< [s]
    double                    max_log_likelihood = 0;
    double                    min_log_likelihood = 0;

    Output() = default;
  };

  static Output run(const Input& in);
};

/** Takes a global and a local metric map, a SE(2) ROI, and tries to match
 *  the local map in the global map by running ICP from all initial guesses
 *  defined by a regular SE(2) lattice, returning the result as a SE(3) hashed
 *  lattice.
 *
 * This method is based on mp2p_icp ICP pipelines, refer to the project
 * documentation.
 *
 * \ingroup mola_relocalization_grp
 */
struct RelocalizationICP_SE2
{
  struct ProgressFeedback
  {
    ProgressFeedback() = default;

    size_t              current_cell = 0;
    size_t              total_cells  = 0;
    mrpt::math::TPose3D cell_init_guess;
    double              obtained_icp_quality = .0;
  };

  struct Input
  {
    mp2p_icp::metric_map_t reference_map;
    mp2p_icp::metric_map_t local_map;

    /** If provided more than one, several ICP runs will be triggered in
     * parallel threads. Only do so if the reference map supports concurrent
     * alignments from different initial guesses (maps that prepare a submap
     * per ICP run, like mola::KeyframePointCloudMap, do not).
     */
    std::vector<mp2p_icp::ICP::Ptr> icp_pipeline;
    mp2p_icp::Parameters            icp_parameters;
    double                          icp_minimum_quality = 0.50;

    /** Initial guesses: a regular lattice in (x,y,yaw). If the yaw range
     *  spans a full turn, its ends are not duplicated. */
    struct InputLattice
    {
      mrpt::math::TPose2D corner_min, corner_max;
      double              resolution_xy  = 1.0;
      double              resolution_phi = mrpt::DEG2RAD(40.0);

      /// Fixed values of the other DOFs, for all initial guesses
      double z = 0, pitch = 0, roll = 0;
    };
    InputLattice initial_guess_lattice;

    struct OutputLattice
    {
      double resolution_xyz   = 0.10;
      double resolution_yaw   = mrpt::DEG2RAD(5.0);
      double resolution_pitch = mrpt::DEG2RAD(5.0);
      double resolution_roll  = mrpt::DEG2RAD(5.0);
    };
    OutputLattice output_lattice;

    std::function<void(const ProgressFeedback&)> on_progress_callback;

    /** If provided, checked before each ICP run: once it returns true, the
     *  remaining initial guesses are skipped (e.g. on shutdown), and the
     *  output is marked as aborted. */
    std::function<bool()> abort_requested;

    Input() = default;
  };

  /// One ICP result, from one initial guess
  struct Candidate
  {
    mrpt::math::TPose3D pose;  //!< ICP solution
    double              quality = .0;
    mrpt::math::TPose3D initial_guess;
  };

  struct Output
  {
    mola::HashedSetSE3 found_poses;

    /// ICP results with quality >= icp_minimum_quality, best first
    std::vector<Candidate> candidates;

    double time_cost = .0;  //!< [s]

    /// True if Input::abort_requested stopped the search before its end
    bool aborted = false;

    Output() = default;
  };

  static Output run(const Input& in);
};

/** Groups relocalization candidates into modes (candidates close to each
 *  other), to tell whether the best one is clearly better than any other
 *  distinct pose. See select_relocalization_candidate().
 *
 * \ingroup mola_relocalization_grp
 */
struct CandidateSelectionParameters
{
  /// Candidates closer than these belong to the same mode
  double same_mode_max_distance = 1.0;  //!< [m]
  double same_mode_max_yaw      = mrpt::DEG2RAD(15.0);  //!< [rad]

  /// The best mode must beat the second best one by at least this quality
  double min_quality_margin = 0.05;
};

struct CandidateSelection
{
  std::optional<RelocalizationICP_SE2::Candidate> best;

  /// Best candidate of any other mode, if any
  std::optional<RelocalizationICP_SE2::Candidate> runner_up;

  /// Number of distinct modes found
  size_t mode_count = 0;

  /// True if there is a best candidate, and no other mode is close to it in
  /// quality
  bool unambiguous = false;
};

/** Runs ICP again from the best candidate of each mode (at most `max_modes`
 *  of them, best first), and returns the results, best first. The search
 *  ICP must converge from far, so its quality may not tell apart nearby
 *  poses: use here a stricter one (e.g. shorter matching distances), whose
 *  quality does.
 *
 * \ingroup mola_relocalization_grp
 */
auto refine_relocalization_candidates(
    const std::vector<RelocalizationICP_SE2::Candidate>& candidates,
    const mp2p_icp::metric_map_t& local_map, const mp2p_icp::metric_map_t& reference_map,
    mp2p_icp::ICP& icp, const mp2p_icp::Parameters& icp_parameters,
    const CandidateSelectionParameters& modes, size_t max_modes = 20)
    -> std::vector<RelocalizationICP_SE2::Candidate>;

/** Picks the best of a set of candidates (e.g. RelocalizationICP_SE2::Output::candidates),
 *  and tells whether it is unambiguous.
 *
 * \ingroup mola_relocalization_grp
 */
auto select_relocalization_candidate(
    const std::vector<RelocalizationICP_SE2::Candidate>& candidates,
    const CandidateSelectionParameters&                  params = {}) -> CandidateSelection;

/** Parameters of search_scan_in_map().
 *
 * \ingroup mola_relocalization_grp
 */
struct ScanSearchParameters
{
  // Searched region, around the central pose:
  double half_xy  = 3.0;  //!< [m] Half side of the square in x and y
  double half_z   = 0.0;  //!< [m] Same, in height
  double half_yaw = mrpt::DEG2RAD(60.0);  //!< [rad]

  double voxel_size = 0.5;  //!< [m] Also the step in x and y
  double yaw_step   = mrpt::DEG2RAD(3.0);  //!< [rad]

  // Points of the scan in use: one per voxel (of the scan), so that near surfaces do not count more
  // than far ones. The ground overlaps the map at any pose, so the points close to the lowest ones
  // are left out, unless there are too few others.
  double max_range     = 45.0;  //!< [m] Horizontal distance to the sensor
  double max_height    = 8.0;  //!< [m] Over or under the sensor
  double ground_height = 0.4;  //!< [m] Over the lowest points
  size_t max_points    = 800;

  // Optional preference for the places close to the expected position, e.g. that of the last known
  // motion: what the overlap loses per meter of distance to it.
  std::optional<mrpt::math::TPoint3D> expected_position;
  double                              loss_per_meter = 0.0;  //!< [1/m]

  // Results closer than both of these are the same one:
  double min_distance     = 2.0;  //!< [m] In x and y
  double min_yaw_distance = mrpt::DEG2RAD(15.0);  //!< [rad]
  size_t max_results      = 16;
};

/// One result of search_scan_in_map()
struct ScanSearchResult
{
  mrpt::math::TPose3D pose;
  double              overlap = .0;  //!< [0,1] Share of the points of the scan on the map

  /// The overlap, minus the loss of its distance to the expected position, if any (not under 0).
  double score = .0;
};

/** Finds the poses where a scan overlaps a map of points the most, over a regular grid of x, y, z
 *  and yaw around `center`, whose pitch and roll are kept.
 *
 *  It only counts how many points of the scan fall in occupied voxels of the map, for all the poses
 *  of the grid. So it is fast and needs no initial guess nor normals, but it is as coarse as its
 *  voxels, and the best overlap is not always the right place: refine the results with ICP (see
 *  refine_relocalization_candidates()), and then compare their quality (see
 *  select_relocalization_candidate()). There are results even if the scan is not in the map at all,
 *  so check the ICP quality of the selected one, too, before using it.
 *
 *  \param map The points of the map, in one or more layers.
 *  \param scan The points of the scan, in its own frame.
 *  \return The distinct poses with the best scores, best first. Empty if the scan has no valid
 *          points.
 *
 * \ingroup mola_relocalization_grp
 */
auto search_scan_in_map(
    const std::vector<const mrpt::maps::CPointsMap*>& map, const mrpt::maps::CPointsMap& scan,
    const mrpt::math::TPose3D& center, const ScanSearchParameters& params = {})
    -> std::vector<ScanSearchResult>;

/** Finds the SE(2) poses with the top given percentile likelihood, and returns
 *  them sorted by likelihood (higher values are better matches).
 *
 *  \param grid To be used with the output of RelocalizationLikelihood_SE2
 *  \param percentile If set to 0.99, only those poses with a likelihood >=99%
 *         of the whole pdf will be returned.
 *
 *
 * \ingroup mola_relocalization_grp
 */
auto find_best_poses_se2(const mrpt::poses::CPosePDFGrid& grid, const double percentile = 0.99)
    -> std::map<double, mrpt::math::TPose2D>;

}  // namespace mola
