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

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @class IContext
 * @brief A simulation object that client APIs operate on, such as a stage context or a view.
 * @details The interface declares no operations. A context provides its capabilities, such as IData, IPrim or
 * IStage, by also implementing those interfaces, and callers discover them with a dynamic cast. ISimulationView
 * derives from it. Python binds each context with IContext as its base class, so an implementation lists IContext as
 * its first base.
 */
class IContext
{
public:
    /**
     * @brief Destroys the context interface.
     */
    virtual ~IContext() = default;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
