.. _simplemap-keyframe-metadata:

============================
Simple-map keyframe metadata
============================
Simple-maps (``.simplemap`` files, ``mrpt::maps::CSimpleMap``) store a sequence of keyframes, each one a
pose and the observations taken there. Tools that build or process a map often need facts about each
keyframe that are not observations: the bounding box of its scan, the velocities used to de-skew it, the place
it belongs to... The **MOLA keyframe metadata** is where those facts are kept, inside the keyframe itself, so
they follow it through every tool that cuts, joins, levels or transforms the map.

This page describes **version 1** of the format.

|

Where it is stored
-------------------
- Each keyframe holds **at most one** ``mrpt::obs::CObservationComment`` with ``sensorLabel`` equal to
  ``metadata``. Its ``timestamp`` is the reference time of the keyframe (for LiDAR odometry, the scan time the
  keyframe pose refers to).
- Its ``text`` is a **YAML map**, written in block style. Each top-level key holds one fact about that keyframe.

Example, from a keyframe saved by :ref:`MOLA-LO <mola_lidar_odometry>` and partitioned into places afterwards
(the velocity buffer shortened):

.. code-block:: yaml

    frame_bbox_min: '[-1.983328 -15.201783 -0.989350]'
    frame_bbox_max: '[5.140738 2.812885 1.424790]'
    local_velocity_buffer:
      parameters:
        max_time_window: 0.5
      state:
        reference_zero_time: 1649764542.0114455
        linear_velocities:
          1649764541.6109204: '[0.701129 -0.173613 -0.070121]'
        angular_velocities:
          1649764541.5612061: '[0.107190 -0.262536 0.041762]'
    deskew_twist:
      - 0.70112
      - -0.17361
      - -0.07012
      - 0.10719
      - -0.26254
      - 0.04176
    place:
      id: 3
      flags:
        - closed
      params_hash: 2873211234

|

Versioning
-----------
- The optional top-level key ``version`` (an integer) gives the format version. **A missing** ``version``
  **means 1**: that is what MOLA-LO has always written (the legacy format is version 1), and writers of version
  1 may omit it.
- Adding new keys does not change the version. It only increases if the meaning or layout of an existing key
  changes in a way old readers would misread. A reader that finds a version higher than the one it knows should
  not trust the keys it reads, and warn.

|

Rules
------
**Ownership of keys.** Each top-level key belongs to one producer, the only tool that writes or changes it.
Existing keys keep their names. A new producer picks a new, descriptive ``snake_case`` key, and adds it to the
table below. Two exceptions, both for ``place``: it has two kinds of producers that compute it the same way
(``sm-cli partition`` for a whole map, and live place-partition modules through the mapper), and the last one that
partitions a map replaces it; and ``sm-cli join`` renumbers its ``id`` (see below), the only change a tool other
than a producer makes to a key.

**Keep what you do not know.** Every tool that rewrites a keyframe (to add its own key, to move its pose, to copy
it into another map...) keeps all the keys it does not own, as they are. The C++ helpers below go further and keep
the text of those entries byte for byte, since parsing and writing YAML again may change how numbers and strings
are written.

**Per-keyframe facts only.** Nothing about the whole map goes into the metadata of one keyframe (e.g. a list of
places in the first keyframe): cutting the map, or joining it with another one, would break it. Map-level views,
such as the list of places with their keyframes, are rebuilt from the keyframes when a map is loaded.

**Do not assume a key is there.** A keyframe may carry the keys of some tools and not of others (a map built with
another front end, a keyframe added by hand...), and may have no metadata at all.

|

Known keys
-----------

.. list-table::
   :header-rows: 1
   :widths: 22 22 34 22

   * - Key
     - Producer
     - Contents
     - Readers
   * - ``frame_bbox_min``, ``frame_bbox_max``
     - :ref:`MOLA-LO <mola_lidar_odometry>`
     - Bounding box of the keyframe's points in the vehicle frame, as a quoted string ``'[x y z]'``.
     - Simple-map loop closure (submap bounding boxes).
   * - ``local_velocity_buffer``
     - MOLA-LO
     - Linear and angular velocities around the scan time (IMU and odometry), to de-skew the scan again.
     - :ref:`sm2mm <app_sm2mm>` (de-skew filters), MOLA-LO (local map rebuilds).
   * - ``deskew_twist``
     - MOLA-LO
     - ``[vx vy vz wx wy wz]``: the twist the scan was de-skewed with.
     - MOLA-LO (local map rebuilds).
   * - ``map_frame_relevel_rotation``
     - MOLA-LO (map gravity estimation)
     - A change of the map frame applied during the run (quoted pose string): poses before and after it are not
       comparable.
     - Informational.
   * - ``place``
     - ``sm-cli partition``, and live place-partition modules (written into the map by
       :ref:`mola_mapper <mola_mapper>` when it saves it)
     - The place of the keyframe, see below.
     - ``sm-cli level-walls --by-submap``.
   * - ``version``
     - Any writer of a version other than 1
     - Format version (see above).
     - All readers.

**The** ``place`` **key.** A place is a group of keyframes that observe the same part of the environment,
whenever they were visited (a room, a corridor, a storey). ``sm-cli partition`` writes it for a whole map, and a
live place-partition module running next to the mapper sends it to the mapper, which saves the final values with
the map. Its fields:

- ``id``: an unsigned integer, unique within the map but not necessarily consecutive. Keyframes with the same id
  belong to the same place.
- ``flags`` (optional, a sequence): ``unpartitioned`` when the partition found no clear boundary inside that part
  and kept it whole (e.g. a path in the open: it may span what one would call several places), and ``closed`` when a
  live partition stopped changing that place because it was not observed for a while. Unknown flags are ignored.
- ``params_hash``: a short hash of the partition parameters, to tell keyframes partitioned with different settings
  apart.

|

What the map tools do with it
------------------------------
:ref:`sm-cli <app_sm-cli>` keeps the metadata of every keyframe it copies:

- ``cut`` and ``trim`` copy keyframes with their metadata unchanged. A place may then be only partly in the output;
  its keyframes keep their id.
- ``join`` keeps the metadata, but **renumbers place ids**: those of each input map are moved past the largest id
  of the maps before it, so places of different maps never share an id.
- ``level``, ``level-walls`` and ``tf`` change poses only. The metadata is unchanged (bounding boxes and
  velocities are in the vehicle frame).
- ``partition`` writes ``place`` (replacing an older one) and keeps every other key.

|

C++ API
--------
The helpers are in mp2p_icp (``#include <mp2p_icp/keyframe_metadata.h>``, feature macro
``MP2P_ICP_HAS_KEYFRAME_METADATA``):

.. code-block:: cpp

    #include <mp2p_icp/keyframe_metadata.h>
    #include <mrpt/maps/CSimpleMap.h>

    mrpt::maps::CSimpleMap sm;
    sm.loadFromFile("map.simplemap");

    for (auto& kf : sm)
    {
        // Read: the YAML map, or nothing if the keyframe has no metadata
        if (const auto md = mp2p_icp::get_keyframe_metadata(*kf.sf); md)
        {
            if (mp2p_icp::keyframe_metadata_version(*md) == 1 && md->has("place"))
            {
                const auto placeId = (*md)["place"]["id"].as<uint32_t>();
            }
        }

        // Write one key of your own, keeping every other entry byte for byte.
        // Keyframes may share their observations with other maps: work on a copy.
        mrpt::containers::yaml value = mrpt::containers::yaml::Map();
        value["score"]                = 0.8;
        auto sf = std::make_shared<mrpt::obs::CSensoryFrame>(*kf.sf);
        mp2p_icp::set_keyframe_metadata(*sf, "my_tool", value);
        kf.sf = sf;
    }
    sm.saveToFile("map_out.simplemap");

``set_keyframe_metadata()`` with a null value removes a key, creates the comment if the keyframe has none
(stamped with its first observation time, or a given one), and never modifies the existing comment object: it
replaces it with a modified copy. ``find_keyframe_metadata_obs()`` returns the comment itself (e.g. for its
timestamp).

For places, ``mp2p_icp_filters::KeyframePlace::FromKeyframe()`` reads the ``place`` of a keyframe, and
``write_keyframe_places()`` / ``simplemap_partition_from_places()`` (``mp2p_icp_filters/simplemap_partition.h``)
write a whole partition into a map and read it back.

Inside a running MOLA system, modules give per-keyframe values to the central map with
``mola::SharedKeyframeMap::set_keyframe_metadata(key, {keyframe_id: value}, lastValues)``: the mapper merges them
into each keyframe's comment when it saves the simple-map. It returns ``false`` when the map keeps no keyframe
metadata (the default of the interface), and when the map was already saved: a writer must check it. At the end of
the run, the mapper waits for every key written so far to get its last values (``lastValues = true``), but only up
to its ``keyframe_metadata_timeout`` parameter (30 s by default); after that it warns and saves the values it has.
