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
 * @file   StableHashMap.h
 * @brief  Hash map whose values do not move when the map grows
 * @author Jose Luis Blanco Claraco
 * @date   Dec 25, 2026
 */
#pragma once

#include <tsl/robin_map.h>

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace mola
{
/** A hash map for large values, with the subset of the interface of
 *  tsl::robin_map used by the map classes.
 *
 *  The hash table only holds the keys and the number of the slot of each value.
 *  Values are stored in blocks of fixed size, so:
 *  - growing the table, which happens in the middle of one insertion, does not
 *    copy the values, only a few bytes per element;
 *  - looking for a key does not read the values of other keys;
 *  - pointers to values are valid until their key is erased.
 *
 *  The slots of erased elements are used again by later insertions. Their
 *  values are not destroyed until then.
 *
 *  Elements are visited in the same order as in a tsl::robin_map that went
 *  through the same insertions and removals.
 */
template <class Key, class Value, class Hash>
class StableHashMap
{
 private:
  using index_t = tsl::robin_map<Key, uint32_t, Hash>;

  template <class MAP, class INDEX_IT, class VALUE>
  class Iterator
  {
   public:
    using value_type = std::pair<const Key&, VALUE&>;

    /// Keeps the pair alive while a member of it is accessed.
    struct Arrow
    {
      value_type  p;
      value_type* operator->() { return &p; }
    };

    Iterator(MAP& map, INDEX_IT it) : map_(&map), it_(it) {}

    value_type operator*() const { return {it_->first, value()}; }
    Arrow      operator->() const { return {**this}; }
    VALUE&     value() const { return map_->at_slot(it_->second); }

    Iterator& operator++()
    {
      ++it_;
      return *this;
    }
    bool operator==(const Iterator& o) const { return it_ == o.it_; }
    bool operator!=(const Iterator& o) const { return !(*this == o); }

   private:
    MAP*     map_;
    INDEX_IT it_;
  };

 public:
  StableHashMap()  = default;
  ~StableHashMap() = default;

  StableHashMap(const StableHashMap&) = default;
  /// The other map is left empty.
  StableHashMap(StableHashMap&& o) noexcept { swap(o); }
  /// Copies, or moves and leaves the other map empty.
  StableHashMap& operator=(StableHashMap o) noexcept
  {
    swap(o);
    return *this;
  }

  using iterator = Iterator<StableHashMap, typename index_t::iterator, Value>;
  using const_iterator =
      Iterator<const StableHashMap, typename index_t::const_iterator, const Value>;

  [[nodiscard]] iterator       begin() { return {*this, index_.begin()}; }
  [[nodiscard]] iterator       end() { return {*this, index_.end()}; }
  [[nodiscard]] const_iterator begin() const { return {*this, index_.cbegin()}; }
  [[nodiscard]] const_iterator end() const { return {*this, index_.cend()}; }

  [[nodiscard]] std::size_t size() const { return index_.size(); }
  [[nodiscard]] bool        empty() const { return index_.empty(); }

  [[nodiscard]] iterator       find(const Key& k) { return {*this, index_.find(k)}; }
  [[nodiscard]] const_iterator find(const Key& k) const { return {*this, index_.find(k)}; }

  /// Adds the element if the key is new. Returns the element, and whether it is new.
  /// If the constructor of the value throws, the key stays, with an unspecified value.
  template <class... ARGS>
  std::pair<iterator, bool> try_emplace(const Key& k, ARGS&&... args)
  {
    // In this order, an exception at any point leaves a valid map:
    const uint32_t slot    = prepareNextSlot();
    const auto [it, isNew] = index_.try_emplace(k, slot);
    if (isNew)
    {
      takeNextSlot();
      at_slot(slot) = Value(std::forward<ARGS>(args)...);
    }
    return {iterator(*this, it), isNew};
  }

  std::pair<iterator, bool> insert_or_assign(const Key& k, const Value& v)
  {
    auto r          = try_emplace(k);
    r.first.value() = v;
    return r;
  }

  Value& operator[](const Key& k) { return try_emplace(k).first.value(); }

  std::size_t erase(const Key& k)
  {
    const auto it = index_.find(k);
    if (it == index_.end())
    {
      return 0;
    }
    freeSlots_.push_back(it->second);
    index_.erase(it);
    return 1;
  }

  void reserve(std::size_t n) { index_.reserve(n); }

  void clear()
  {
    index_.clear();
    blocks_.clear();
    freeSlots_.clear();
    slotCount_ = 0;
  }

  void swap(StableHashMap& o) noexcept
  {
    std::swap(index_, o.index_);
    std::swap(blocks_, o.blocks_);
    std::swap(freeSlots_, o.freeSlots_);
    std::swap(slotCount_, o.slotCount_);
  }

 private:
  static constexpr std::size_t BLOCK_SIZE = 1024;

  index_t                         index_;
  std::vector<std::vector<Value>> blocks_;  ///< all of BLOCK_SIZE elements
  std::vector<uint32_t>           freeSlots_;
  uint32_t                        slotCount_ = 0;  ///< used at some time

  [[nodiscard]] Value&       at_slot(uint32_t s) { return blocks_[s / BLOCK_SIZE][s % BLOCK_SIZE]; }
  [[nodiscard]] const Value& at_slot(uint32_t s) const
  {
    return blocks_[s / BLOCK_SIZE][s % BLOCK_SIZE];
  }

  /// The slot for the next new element, whose block exists. It is not taken yet.
  [[nodiscard]] uint32_t prepareNextSlot()
  {
    if (!freeSlots_.empty())
    {
      return freeSlots_.back();
    }
    if (slotCount_ / BLOCK_SIZE >= blocks_.size())
    {
      blocks_.emplace_back(BLOCK_SIZE);
    }
    return slotCount_;
  }

  void takeNextSlot() noexcept
  {
    if (!freeSlots_.empty())
    {
      freeSlots_.pop_back();
    }
    else
    {
      slotCount_++;
    }
  }
};

}  // namespace mola
