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
 * @file   test-mola_metric_maps_stable_hash_map.cpp
 * @brief  mola::StableHashMap against tsl::robin_map: same contents, visited in
 *         the same order, and values that do not move.
 * @author Jose Luis Blanco Claraco
 * @date   Dec 26, 2026
 */

#include <mola_metric_maps/StableHashMap.h>
#include <mola_metric_maps/index3d_t.h>
#include <mrpt/core/exceptions.h>
#include <tsl/robin_map.h>

#include <array>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace
{
using Key  = mola::index3d_t<int32_t>;
using Hash = mola::index3d_hash<int32_t>;

struct Value
{
  Value() = default;
  explicit Value(int i) : id(i) {}

  int                   id = 0;
  std::array<float, 40> data{};  // as large as those it is meant for
};

using StableMap    = mola::StableHashMap<Key, Value, Hash>;
using ReferenceMap = tsl::robin_map<Key, Value, Hash>;

void check_same(const StableMap& m, const ReferenceMap& ref)
{
  ASSERT_EQUAL_(m.size(), ref.size());
  ASSERT_EQUAL_(m.empty(), ref.empty());

  auto it = m.begin();
  for (const auto& [k, v] : ref)
  {
    ASSERT_(it != m.end());
    ASSERT_(it->first == k);
    ASSERT_EQUAL_(it->second.id, v.id);
    ASSERT_EQUAL_(m.find(k).value().id, v.id);
    ++it;
  }
  ASSERT_(it == m.end());
}

class RandomKeys
{
 public:
  Key operator()() { return {dist_(rng_), dist_(rng_), dist_(rng_)}; }

 private:
  std::mt19937                           rng_{123};
  std::uniform_int_distribution<int32_t> dist_{-12, 12};
};

// Random insertions and removals. The map grows first, and then shrinks:
void test_random_operations()
{
  StableMap    m;
  ReferenceMap ref;
  RandomKeys   randomKey;
  std::mt19937 rng(77);

  int nextId = 1;
  for (int round = 0; round < 60; round++)
  {
    const int removals = round < 30 ? 1 : 6;  // out of 8
    for (int i = 0; i < 1000; i++)
    {
      const Key k = randomKey();
      if (static_cast<int>(rng() % 8) < removals)
      {
        ASSERT_EQUAL_(m.erase(k), ref.erase(k));
        ASSERT_(m.find(k) == m.end());
        continue;
      }

      const int id = nextId++;
      switch (rng() % 3)
      {
        case 0:
        {
          const auto [it, isNew]       = m.try_emplace(k, id);
          const auto [itRef, isNewRef] = ref.try_emplace(k, id);
          ASSERT_EQUAL_(isNew, isNewRef);
          ASSERT_EQUAL_(it->second.id, itRef->second.id);
          break;
        }
        case 1:
        {
          const bool isNew = m.insert_or_assign(k, Value(id)).second;
          ASSERT_EQUAL_(isNew, ref.insert_or_assign(k, Value(id)).second);
          break;
        }
        default:
          // A slot used before must not show its old value:
          ASSERT_EQUAL_(m[k].id, ref[k].id);
          m[k].id   = id;
          ref[k].id = id;
          break;
      }
    }
    check_same(m, ref);
  }
}

void test_values_do_not_move()
{
  constexpr int N = 20000;

  StableMap                           m;
  std::vector<std::pair<int, Value*>> values;
  for (int i = 0; i < N; i++)
  {
    values.emplace_back(i, &m.try_emplace(Key(i, -i, 2 * i), i).first.value());
  }
  // Remove half of them, and add others. The first ones take the slots left:
  std::set<const Value*> freed;
  for (int i = 0; i < N; i += 2)
  {
    freed.insert(values[static_cast<std::size_t>(i)].second);
    ASSERT_EQUAL_(m.erase(Key(i, -i, 2 * i)), 1U);
  }
  for (int i = N; i < 3 * N; i++)
  {
    const Value*      v        = &m.try_emplace(Key(i, -i, 2 * i), i).first.value();
    const std::size_t expected = freed.empty() ? 0 : 1;
    ASSERT_EQUAL_(freed.erase(v), expected);
  }
  ASSERT_(freed.empty());
  for (const auto& [i, ptr] : values)
  {
    const auto it = m.find(Key(i, -i, 2 * i));
    if (i % 2 == 0)
    {
      ASSERT_(it == m.end());
      continue;
    }
    ASSERT_(&it.value() == ptr);
    ASSERT_EQUAL_(ptr->id, i);
  }
}

void test_copy_swap_clear()
{
  StableMap    a;
  ReferenceMap refA;
  for (int i = 0; i < 3000; i++)
  {
    a[Key(i, 0, 0)]    = Value(i);
    refA[Key(i, 0, 0)] = Value(i);
  }

  // Changing a copy does not change the original:
  StableMap b = a;
  check_same(b, refA);
  b[Key(5, 0, 0)].id = -1;
  b.erase(Key(7, 0, 0));
  check_same(a, refA);

  ReferenceMap refB     = refA;
  refB[Key(5, 0, 0)].id = -1;
  refB.erase(Key(7, 0, 0));
  check_same(b, refB);

  a.swap(b);
  check_same(a, refB);
  check_same(b, refA);

  // A map that was moved from is empty, and can be used again:
  StableMap c = std::move(a);
  check_same(c, refB);
  for (StableMap* moved : {&a, &c})
  {
    if (moved == &c)
    {
      a = std::move(c);
      check_same(a, refB);
    }
    ASSERT_(moved->empty());
    for (int i = 0; i < 1500; i++)
    {
      (*moved)[Key(i, 1, 1)].id = i;
    }
    ASSERT_EQUAL_(moved->size(), 1500U);
    ASSERT_EQUAL_(moved->find(Key(1499, 1, 1))->second.id, 1499);
  }

  a.clear();
  ASSERT_(a.empty());
  ASSERT_(a.begin() == a.end());
  a[Key(1, 2, 3)].id = 9;
  ASSERT_EQUAL_(a.size(), 1U);
  ASSERT_EQUAL_(a.find(Key(1, 2, 3))->second.id, 9);
}
// A value whose constructor fails does not leave two keys with one slot:
void test_exception_in_constructor()
{
  struct Throws
  {
    Throws() = default;
    explicit Throws(int i) : id(i)
    {
      if (i < 0)
      {
        throw std::runtime_error("negative");
      }
    }
    int id = 0;
  };
  mola::StableHashMap<Key, Throws, Hash> m;
  m.try_emplace(Key(0, 0, 0), 10);

  bool thrown = false;
  try
  {
    m.try_emplace(Key(1, 0, 0), -1);
  }
  catch (const std::runtime_error&)
  {
    thrown = true;
  }
  ASSERT_(thrown);

  m.try_emplace(Key(2, 0, 0), 12);
  m[Key(1, 0, 0)].id = 11;
  ASSERT_EQUAL_(m.find(Key(0, 0, 0))->second.id, 10);
  ASSERT_EQUAL_(m.find(Key(1, 0, 0))->second.id, 11);
  ASSERT_EQUAL_(m.find(Key(2, 0, 0))->second.id, 12);
}
}  // namespace

int main()
{
  try
  {
    test_random_operations();
    test_values_do_not_move();
    test_copy_swap_clear();
    test_exception_in_constructor();
    std::cout << "Test successful." << std::endl;
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
