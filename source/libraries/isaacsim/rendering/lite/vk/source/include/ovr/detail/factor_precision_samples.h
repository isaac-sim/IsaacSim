// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/instance_transform_source.h>
#include <ovr/scene.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <istream>
#include <limits>
#include <locale>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovr::detail {
// Diagnostic interchange, independent of GPU objects and CPU world caches.
// Version 1: OVR_FACTOR_PRECISION 1 <count>, followed by whitespace-delimited
// rows: slot parent local parent[16] local[16] boundsMin[3] boundsMax[3].
// Matrices retain the provider's row-major local*parent interpretation. Bounds
// enclose all nonempty draws using that slot; min>max means unavailable/invalid.
struct FactorPrecisionSample {
  uint32_t slot{}, parent{}, local{};
  std::array<double,16> parentMatrix{}, localMatrix{};
  std::array<float,3> boundsMin{1,1,1}, boundsMax{-1,-1,-1};
};

inline size_t writeFactorPrecisionSamples(
    std::ostream& output, const InstanceTransformSource& source,
    std::span<const Draw> draws, size_t samplesPerParentRange=64) {
  if (!samplesPerParentRange || samplesPerParentRange>64)
    throw std::invalid_argument("Factor samples require 1 to 64 positions per range");
  const auto factors=source.factors();
  std::vector<FactorPrecisionSample> samples;
  if (factors) {
    const auto first=source.firstFactoredSlot();
    const auto locals=source.localIndices();
    for (const auto range:source.parentRanges()) {
      if (!range.count) continue;
      const size_t count=std::min<size_t>(range.count,samplesPerParentRange);
      for (size_t i=0;i<count;++i) {
        const uint64_t offset=count==1?0:uint64_t(i)*(range.count-1)/(count-1);
        const size_t slot=size_t(range.first)+offset;
        if (slot<first || slot-first>=locals.size() ||
            range.parent>=factors->parentCount())
          throw std::logic_error("Factor sample binding outside source");
        const auto local=locals[slot-first];
        if (local>=factors->localCount())
          throw std::logic_error("Factor sample local outside source");
        samples.push_back({uint32_t(slot),range.parent,local,
                           factors->parents()[range.parent],factors->localMatrix(local)});
      }
    }
  }
  std::sort(samples.begin(),samples.end(),[](const auto& a,const auto& b) {
    return a.slot<b.slot;
  });
  samples.erase(std::unique(samples.begin(),samples.end(),[](const auto& a,const auto& b) {
    return a.slot==b.slot;
  }),samples.end());
  // Visit only sampled slots covered by each draw. No placement/world scan is
  // needed even when a draw contains millions of instances.
  std::vector<uint8_t> boundsState(samples.size()); // 0 missing, 1 valid, 2 invalid
  for (const auto& draw:draws) {
    if (!draw.indexCount || !draw.instanceCount) continue;
    const bool valid=[&] {
      for (size_t axis=0;axis<3;++axis)
        if (!std::isfinite(draw.boundsMin[axis]) || !std::isfinite(draw.boundsMax[axis]) ||
            draw.boundsMin[axis]>draw.boundsMax[axis]) return false;
      return true;
    }();
    const uint64_t end=uint64_t(draw.firstInstance)+draw.instanceCount;
    auto row=std::lower_bound(samples.begin(),samples.end(),draw.firstInstance,
                             [](const auto& sample,uint32_t slot) {return sample.slot<slot;});
    for (;row!=samples.end() && row->slot<end;++row) {
      auto& state=boundsState[size_t(row-samples.begin())];
      if (state==2) continue;
      if (!valid) {
        state=2;row->boundsMin={1,1,1};row->boundsMax={-1,-1,-1};
      } else if (!state) {
        state=1;row->boundsMin=draw.boundsMin;row->boundsMax=draw.boundsMax;
      } else {
        for (size_t axis=0;axis<3;++axis) {
          row->boundsMin[axis]=std::min(row->boundsMin[axis],draw.boundsMin[axis]);
          row->boundsMax[axis]=std::max(row->boundsMax[axis],draw.boundsMax[axis]);
        }
      }
    }
  }
  // Decimal max_digits10 preserves every captured double and float exactly.
  const auto flags=output.flags();const auto precision=output.precision();
  const auto locale=output.getloc();
  struct Restore {
    std::ostream& stream;std::ios_base::fmtflags flags;std::streamsize precision;
    std::locale locale;
    ~Restore() {stream.flags(flags);stream.precision(precision);stream.imbue(locale);}
  } restore{output,flags,precision,locale};
  output.imbue(std::locale::classic());
  output<<std::defaultfloat<<std::setprecision(std::numeric_limits<double>::max_digits10);
  output<<"OVR_FACTOR_PRECISION 1 "<<samples.size()<<'\n';
  for (const auto& sample:samples) {
    output<<sample.slot<<' '<<sample.parent<<' '<<sample.local;
    for (double value:sample.parentMatrix) output<<' '<<value;
    for (double value:sample.localMatrix) output<<' '<<value;
    for (float value:sample.boundsMin) output<<' '<<value;
    for (float value:sample.boundsMax) output<<' '<<value;
    output<<'\n';
  }
  if (!output) throw std::runtime_error("Failed to write factor precision samples");
  return samples.size();
}

inline std::vector<FactorPrecisionSample> readFactorPrecisionSamples(std::istream& input) {
  input.imbue(std::locale::classic());
  std::string magic;unsigned version{};size_t count{};
  if (!(input>>magic>>version>>count) || magic!="OVR_FACTOR_PRECISION" || version!=1)
    throw std::runtime_error("Invalid factor precision sample header");
  std::vector<FactorPrecisionSample> samples;
  // Grow with actual rows, so a corrupt row count cannot request a huge reserve.
  for (size_t i=0;i<count;++i) {
    FactorPrecisionSample sample;
    uint64_t slot{},parent{},local{};
    if (!(input>>slot>>parent>>local) || slot>UINT32_MAX || parent>UINT32_MAX || local>UINT32_MAX)
      throw std::runtime_error("Invalid factor precision sample identity");
    sample.slot=uint32_t(slot);sample.parent=uint32_t(parent);sample.local=uint32_t(local);
    auto read=[&](auto& values) {
      for (auto& value:values)
        if (!(input>>value) || !std::isfinite(value))
          throw std::runtime_error("Invalid factor precision sample value");
    };
    read(sample.parentMatrix);read(sample.localMatrix);read(sample.boundsMin);read(sample.boundsMax);
    if (!samples.empty() && samples.back().slot>=sample.slot)
      throw std::runtime_error("Factor precision samples are not unique and ordered");
    samples.push_back(sample);
  }
  input>>std::ws;
  if (!input.eof()) throw std::runtime_error("Unexpected data after factor precision samples");
  return samples;
}
} // namespace ovr::detail
