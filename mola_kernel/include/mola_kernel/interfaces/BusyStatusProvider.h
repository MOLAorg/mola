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
 * @file   BusyStatusProvider.h
 * @brief  Optional mix-in for modules that process their input asynchronously
 * @author Jose Luis Blanco Claraco
 * @date   Dec 11, 2026
 */
#pragma once

/** Feature macro: mola::BusyStatusProvider exists (and with it,
 *  mola::OfflineReplay in mola_kernel/utils/OfflineReplay.h). */
#define MOLA_KERNEL_HAS_BUSY_STATUS_PROVIDER 1

namespace mola
{
/** Optional mix-in for modules that process their input asynchronously,
 * so an offline driver (mola::OfflineReplay) can wait for them to finish an
 * input before sending the next one. Found with `dynamic_cast`, like
 * DiagnosticsProvider.
 *
 * Consumer contract, for every mola::RawDataConsumer that is meant to be
 * replayed offline, losslessly and deterministically:
 *
 * - **R1** Never block inside `onNewObservation()` waiting for input that has
 *   not arrived yet: hold it back and retry when more input comes. A driver
 *   that waits for the module to be idle before sending that input would
 *   otherwise deadlock.
 * - **R2** isBusy() is true while there is accepted input the module can still
 *   finish **without receiving more input**. Input held back waiting for other
 *   input (e.g. a LiDAR scan waiting for IMU readings covering its time span)
 *   does not count.
 * - **R3** onEndOfInput(): no more input will come; release and process
 *   everything held back. It may return before that work ends: the caller then
 *   waits for isBusy() to become false. It may be called more than once (input
 *   can still arrive from another module flushed later): each call processes
 *   what is held back at that moment.
 * - **R4** Results must depend only on the input sequence: no wall-clock
 *   decisions (timeouts, rates) in the processing path.
 * - **R5** A module whose `onNewObservation()` returns only once the input is
 *   fully processed needs nothing else: it does not need to implement this
 *   interface at all.
 *
 * Readiness is transitive: a module that hands work to another one (e.g. a
 * front-end feeding a state estimator with a background solver) is only done
 * when that one is idle too. Drivers wait for every busy provider, not only
 * for the consumers they deliver to.
 *
 * \ingroup mola_kernel_interfaces_grp
 */
class BusyStatusProvider
{
 public:
  BusyStatusProvider()          = default;
  virtual ~BusyStatusProvider() = default;

  BusyStatusProvider(const BusyStatusProvider&)            = default;
  BusyStatusProvider& operator=(const BusyStatusProvider&) = default;
  BusyStatusProvider(BusyStatusProvider&&)                 = default;
  BusyStatusProvider& operator=(BusyStatusProvider&&)      = default;

  /** True while there is accepted input this module can still finish without
   *  receiving more input. Input held back waiting for other input must not
   *  count. Must be cheap and thread-safe. */
  [[nodiscard]] virtual bool isBusy() const = 0;

  /** No more input will arrive: release and process anything held back.
   *  May return before that work finishes (callers then wait for
   *  isBusy() == false), and may be called more than once. Default: nothing is
   *  ever held back. */
  virtual void onEndOfInput() {}
};

}  // namespace mola
