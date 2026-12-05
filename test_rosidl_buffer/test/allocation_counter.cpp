// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Replacements for the global operator new/delete that count live allocations.
//
// These are deliberately kept in their own translation unit: when they can be
// inlined into the code that allocates, gcc warns about free() being called on
// memory returned by operator new (-Wmismatched-new-delete).

#include "allocation_counter.hpp"

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <new>

namespace
{
std::atomic<int64_t> g_live_allocations{0};
}  // namespace

int64_t live_allocations()
{
  return g_live_allocations.load();
}

void * operator new(std::size_t size)
{
  void * ptr = std::malloc(size ? size : 1);
  if (!ptr) {
    throw std::bad_alloc();
  }
  ++g_live_allocations;
  return ptr;
}

void * operator new(std::size_t size, const std::nothrow_t &) noexcept
{
  void * ptr = std::malloc(size ? size : 1);
  if (ptr) {
    ++g_live_allocations;
  }
  return ptr;
}

void * operator new[](std::size_t size)
{
  return operator new(size);
}

void * operator new[](std::size_t size, const std::nothrow_t & tag) noexcept
{
  return operator new(size, tag);
}

void operator delete(void * ptr) noexcept
{
  if (ptr) {
    --g_live_allocations;
    std::free(ptr);
  }
}

void operator delete(void * ptr, std::size_t) noexcept
{
  operator delete(ptr);
}

void operator delete(void * ptr, const std::nothrow_t &) noexcept
{
  operator delete(ptr);
}

void operator delete[](void * ptr) noexcept
{
  operator delete(ptr);
}

void operator delete[](void * ptr, std::size_t) noexcept
{
  operator delete(ptr);
}

void operator delete[](void * ptr, const std::nothrow_t &) noexcept
{
  operator delete(ptr);
}
