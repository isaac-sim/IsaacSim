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

#include <pxr/external/boost/python/args.hpp>
#include <pxr/external/boost/python/def.hpp>
#include <pxr/external/boost/python/list.hpp>
#include <pxr/external/boost/python/module.hpp>
#include <pxr/external/boost/python/scope.hpp>
#include <pxr/usd/sdf/layer.h>
#include <pxr/usd/sdf/notice.h>
#include <pxr/usd/sdf/schema.h>

#include <algorithm>

PXR_NAMESPACE_USING_DIRECTIVE

namespace
{

bool isIrrelevantValueEdit(const SdfLayerHandle& layer, const SdfPath& path, const SdfChangeList::Entry& entry)
{
    // Property replacement or renaming can remove expressions even if the new attribute is numeric.
    const auto& flags = entry.flags;
    if (!path.IsPropertyPath() || flags.didRename || flags.didAddProperty || flags.didRemoveProperty ||
        flags.didAddPropertyWithOnlyRequiredFields || flags.didRemovePropertyWithOnlyRequiredFields ||
        (entry.infoChanged.empty() && !flags.didChangeAttributeTimeSamples))
    {
        return false;
    }
    for (const auto& field : entry.infoChanged)
    {
        if (field.first != SdfFieldKeys->Default && field.first != SdfFieldKeys->TimeSamples)
        {
            return false;
        }
    }
    // Match discovery.py: only asset and asset[] defaults and time samples can contain expressions.
    const auto type = layer->GetFieldAs<TfToken>(path, SdfFieldKeys->TypeName);
    return !type.IsEmpty() && type != SdfValueTypeNames->Asset.GetAsToken() &&
           type != SdfValueTypeNames->AssetArray.GetAsToken();
}

pxr_boost::python::list getDiscoveryChangedLayers(const SdfNotice::LayersDidChange& notice)
{
    pxr_boost::python::list layers;
    for (const auto& [layer, changes] : notice.GetChangeListVec())
    {
        if (!layer)
        {
            continue;
        }
        const auto& entries = changes.GetEntryList();
        if (entries.empty() || !std::all_of(entries.begin(), entries.end(),
                                            [&changedLayer = layer](const auto& item)
                                            { return isIrrelevantValueEdit(changedLayer, item.first, item.second); }))
        {
            layers.append(layer);
        }
    }
    return layers;
}

} // namespace

PXR_BOOST_PYTHON_MODULE(_isaacsim_gui_stage_variables)
{
    pxr_boost::python::scope().attr("__doc__") = "Filter USD layer changes for Stage Variables discovery.";
    pxr_boost::python::def("get_discovery_changed_layers", getDiscoveryChangedLayers, pxr_boost::python::arg("notice"),
                           R"doc(Return the layers whose edits may change which expression variables they use.

Args:
    notice: The Sdf.Notice.LayersDidChange received by the current notice callback.

Returns:
    Layers to rescan. Edits confined to defaults or time samples on existing
    non-asset attributes leave the cached variable names valid.
)doc");
}
