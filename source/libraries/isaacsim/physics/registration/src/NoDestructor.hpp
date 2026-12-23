// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <new>

namespace isaacsim
{
namespace physics
{
namespace registration
{
namespace details
{

// Holds a value in static storage and never runs its destructor — the NoDestructor
// idiom (cf. absl::NoDestructor / Chromium base::NoDestructor). For a
// process-lifetime singleton whose destructor has no safe time to run, this
// constructs the value once in place (no heap allocation) and leaves it alive until
// the OS reclaims the process.
template <typename Type>
class NoDestructor
{
public:
    NoDestructor()
    {
        ::new (static_cast<void*>(&m_storage)) Type();
    }
    NoDestructor(const NoDestructor&) = delete;
    NoDestructor& operator=(const NoDestructor&) = delete;

    Type& operator*()
    {
        return *get();
    }
    const Type& operator*() const
    {
        return *get();
    }
    Type* operator->()
    {
        return get();
    }
    const Type* operator->() const
    {
        return get();
    }
    Type* get()
    {
        // std::launder: the object was placement-new'd into m_storage, so access
        // through a pointer cast from the storage is only well-defined in C++17
        // after laundering (matches absl::NoDestructor / Chromium base::NoDestructor).
        return std::launder(reinterpret_cast<Type*>(&m_storage));
    }
    const Type* get() const
    {
        return std::launder(reinterpret_cast<const Type*>(&m_storage));
    }

private:
    alignas(Type) unsigned char m_storage[sizeof(Type)];
};

} // namespace details
} // namespace registration
} // namespace physics
} // namespace isaacsim
