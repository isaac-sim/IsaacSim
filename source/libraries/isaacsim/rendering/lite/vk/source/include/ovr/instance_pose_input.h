// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace ovr {
struct AuthoredOrientation {
  double x{}, y{}, z{}, w{1};
  bool operator==(const AuthoredOrientation&) const = default;
};
static_assert(std::is_trivially_copyable_v<AuthoredOrientation> &&
              sizeof(AuthoredOrientation)==4*sizeof(double));

namespace pose_input_detail {
static_assert(sizeof(float)==4 && sizeof(double)==8 &&
              std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);

// Float subnormals become normal binary64 values. Assemble those values with
// integers so a later caller enabling DAZ cannot change an already retained
// source value. Normal values, infinities and NaNs retain ordinary promotion,
// including the platform's existing NaN conversion/exception behavior.
inline double widenFloat(uint32_t bits) noexcept {
  if ((bits&0x7f800000u)!=0)
    return static_cast<double>(std::bit_cast<float>(bits));
  const uint64_t sign=uint64_t(bits&0x80000000u)<<32;
  const uint32_t fraction=bits&0x007fffffu;
  if (!fraction) return std::bit_cast<double>(sign);
  const unsigned leading=31u-unsigned(std::countl_zero(fraction));
  const uint64_t exponent=uint64_t(leading+874u)<<52;
  const uint64_t mantissa=(uint64_t(fraction)<<(52u-leading))&UINT64_C(0x000fffffffffffff);
  return std::bit_cast<double>(sign|exponent|mantissa);
}

// Match the ordinary source decoder's binary16 -> binary32 bit conversion.
// Every finite nonzero half is normal in binary32, so widening cannot depend
// on float-denormal controls. Preserve signed zero and NaN payload/sign bits.
inline double widenHalf(uint16_t bits) noexcept {
  const uint32_t sign=uint32_t(bits&0x8000u)<<16;
  const uint32_t exponent=(bits>>10)&0x1fu, fraction=bits&0x03ffu;
  uint32_t single;
  if (!exponent) {
    if (!fraction) single=sign;
    else {
      const unsigned leading=31u-unsigned(std::countl_zero(fraction));
      single=sign|((leading+103u)<<23)|((fraction<<(23u-leading))&0x007fffffu);
    }
  } else if (exponent==31u) single=sign|0x7f800000u|(fraction<<13);
  else single=sign|((exponent+112u)<<23)|(fraction<<13);
  return widenFloat(single);
}
} // namespace pose_input_detail

// Non-owning native-endian Float32 scalars. The owner must retain stable bytes
// throughout use. Construction checks storage shape, not field cardinality or
// numerical validity; those belong to the consuming transaction. As with span,
// operator[] requires index<size(). Unaligned raw storage is supported.
class PoseFloatView {
public:
  PoseFloatView() noexcept = default;
  template<size_t N>
  PoseFloatView(std::span<const float,N> values) noexcept : bytes_(std::as_bytes(values)) {}
  template<size_t N>
  PoseFloatView(std::span<float,N> values) noexcept : PoseFloatView(std::span<const float,N>(values)) {}
  template<class Allocator>
  PoseFloatView(const std::vector<float,Allocator>& values) noexcept
      : PoseFloatView(std::span<const float>(values)) {}
  template<size_t N>
  PoseFloatView(const std::array<float,N>& values) noexcept : PoseFloatView(std::span<const float,N>(values)) {}
  template<size_t N>
  PoseFloatView(const float (&values)[N]) noexcept : PoseFloatView(std::span<const float,N>(values)) {}

  static PoseFloatView fromBytes(std::span<const std::byte> bytes) {
    if (bytes.size()%sizeof(float)) throw std::invalid_argument("Incomplete packed pose float");
    PoseFloatView result;result.bytes_=bytes;return result;
  }
  size_t size() const noexcept { return bytes_.size()/sizeof(float); }
  bool empty() const noexcept { return bytes_.empty(); }
  std::span<const std::byte> bytes() const noexcept { return bytes_; }
  float operator[](size_t index) const noexcept {
    float value;std::memcpy(&value,bytes_.data()+index*sizeof(float),sizeof(value));return value;
  }
  PoseFloatView first(size_t count) const { return subspan(0,count); }
  PoseFloatView subspan(size_t offset,size_t count=std::dynamic_extent) const {
    if (offset>size() || (count!=std::dynamic_extent && count>size()-offset))
      throw std::out_of_range("Packed pose float subview outside source");
    if (count==std::dynamic_extent) count=size()-offset;
    return fromBytes(bytes_.subspan(offset*sizeof(float),count*sizeof(float)));
  }
private:
  std::span<const std::byte> bytes_;
};

// Non-owning native-endian xyzw rows. Packed finite values represent the exact
// authored values decoded under ordinary gradual arithmetic, independent of a
// later DAZ change. Consumers requiring source-time conversions in other FP
// modes or preserved non-finite conversion behavior should retain Double rows.
class PoseOrientationView {
public:
  enum class Storage : uint8_t { Half, Float, Double };
  PoseOrientationView() noexcept = default;
  template<size_t N>
  PoseOrientationView(std::span<const AuthoredOrientation,N> values) noexcept
      : bytes_(std::as_bytes(values)) {}
  template<size_t N>
  PoseOrientationView(std::span<AuthoredOrientation,N> values) noexcept
      : PoseOrientationView(std::span<const AuthoredOrientation,N>(values)) {}
  template<class Allocator>
  PoseOrientationView(const std::vector<AuthoredOrientation,Allocator>& values) noexcept
      : PoseOrientationView(std::span<const AuthoredOrientation>(values)) {}
  template<size_t N>
  PoseOrientationView(const std::array<AuthoredOrientation,N>& values) noexcept
      : PoseOrientationView(std::span<const AuthoredOrientation,N>(values)) {}
  template<size_t N>
  PoseOrientationView(const AuthoredOrientation (&values)[N]) noexcept
      : PoseOrientationView(std::span<const AuthoredOrientation,N>(values)) {}

  static PoseOrientationView fromHalfBytes(std::span<const std::byte> bytes) {
    return fromBytes(bytes,Storage::Half);
  }
  static PoseOrientationView fromFloatBytes(std::span<const std::byte> bytes) {
    return fromBytes(bytes,Storage::Float);
  }
  static PoseOrientationView fromDoubleBytes(std::span<const std::byte> bytes) {
    return fromBytes(bytes,Storage::Double);
  }
  size_t size() const noexcept { return bytes_.size()/rowBytes(storage_); }
  bool empty() const noexcept { return bytes_.empty(); }
  std::span<const std::byte> bytes() const noexcept { return bytes_; }
  Storage storage() const noexcept { return storage_; }
  AuthoredOrientation operator[](size_t index) const noexcept {
    const auto* row=bytes_.data()+index*rowBytes(storage_);
    if (storage_==Storage::Double) {
      AuthoredOrientation result;std::memcpy(&result,row,sizeof(result));return result;
    }
    if (storage_==Storage::Float) {
      uint32_t q[4];std::memcpy(q,row,sizeof(q));
      return {pose_input_detail::widenFloat(q[0]),pose_input_detail::widenFloat(q[1]),
              pose_input_detail::widenFloat(q[2]),pose_input_detail::widenFloat(q[3])};
    }
    uint16_t q[4];std::memcpy(q,row,sizeof(q));
    return {pose_input_detail::widenHalf(q[0]),pose_input_detail::widenHalf(q[1]),
            pose_input_detail::widenHalf(q[2]),pose_input_detail::widenHalf(q[3])};
  }
  PoseOrientationView first(size_t count) const { return subspan(0,count); }
  PoseOrientationView subspan(size_t offset,size_t count=std::dynamic_extent) const {
    if (offset>size() || (count!=std::dynamic_extent && count>size()-offset))
      throw std::out_of_range("Packed pose orientation subview outside source");
    if (count==std::dynamic_extent) count=size()-offset;
    const auto stride=rowBytes(storage_);
    return fromBytes(bytes_.subspan(offset*stride,count*stride),storage_);
  }
private:
  static constexpr size_t rowBytes(Storage storage) noexcept {
    return storage==Storage::Half?4*sizeof(uint16_t):storage==Storage::Float?4*sizeof(float):sizeof(AuthoredOrientation);
  }
  static PoseOrientationView fromBytes(std::span<const std::byte> bytes,Storage storage) {
    if (bytes.size()%rowBytes(storage)) throw std::invalid_argument("Incomplete packed pose orientation");
    PoseOrientationView result;result.bytes_=bytes;result.storage_=storage;return result;
  }
  std::span<const std::byte> bytes_;
  Storage storage_{Storage::Double};
};
static_assert(std::is_trivially_copyable_v<PoseFloatView> &&
              std::is_trivially_copyable_v<PoseOrientationView> &&
              std::is_nothrow_copy_constructible_v<PoseFloatView> &&
              std::is_nothrow_move_constructible_v<PoseFloatView> &&
              std::is_nothrow_copy_constructible_v<PoseOrientationView> &&
              std::is_nothrow_move_constructible_v<PoseOrientationView>);
} // namespace ovr
