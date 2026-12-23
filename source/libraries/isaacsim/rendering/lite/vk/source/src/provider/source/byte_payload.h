// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/immutable_bytes.h>
#include <algorithm>
#include <array>
#include <iterator>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <span>
#include <variant>
#include <vector>
#include <utility>

namespace ovr::source {
// Small inline bytes, a private allocation, or immutable published storage.
// Reads never detach, even through a non-const object. Writable borrows from
// writeData() must end before copying, freezing or modifying the value again.
// Moving or freezing inline bytes can change their address; retain an Owner
// when a stable byte address must survive movement of the payload object.
// No mutable vector or shared pointer is exposed by this interface.
class BytePayload {
    using Bytes = std::vector<uint8_t>;
    using Owner = ovr::ImmutableBytes;
    // Fit common scalar/vector properties without increasing the owner variant.
    static constexpr size_t inline_capacity = 24;
    struct Inline {
        std::array<uint8_t, inline_capacity> values{};
        uint8_t count = 0;
    };
    std::variant<Inline, Bytes, Owner> storage_{Inline{}};


    std::span<const uint8_t> bytes() const noexcept {
        if (const auto* small = std::get_if<Inline>(&storage_))
            return {small->values.data(), small->count};
        if (const auto* private_bytes = std::get_if<Bytes>(&storage_)) return *private_bytes;
        return std::get<Owner>(storage_).view();
    }
public:
    using value_type = uint8_t;
    using const_iterator = std::span<const uint8_t>::iterator;
    BytePayload() = default;
    explicit BytePayload(Owner bytes) noexcept : storage_(std::move(bytes)) {}
    BytePayload(std::initializer_list<uint8_t> values) { assign(values.begin(), values.end()); }
    BytePayload(const BytePayload&) = default;
    BytePayload(BytePayload&& other) noexcept : storage_(std::move(other.storage_)) {
        if (auto* small = std::get_if<Inline>(&other.storage_)) small->count = 0;
    }
    BytePayload& operator=(BytePayload&& other) noexcept {
        if (this != &other) {
            storage_ = std::move(other.storage_);
            if (auto* small = std::get_if<Inline>(&other.storage_)) small->count = 0;
        }
        return *this;
    }
    BytePayload& operator=(const BytePayload& other) {
        if (this == &other) return *this;
        if (const auto* shared = std::get_if<Owner>(&other.storage_)) storage_ = *shared;
        else assign(other.begin(), other.end());
        return *this;
    }
    BytePayload& operator=(std::initializer_list<uint8_t> values) {
        assign(values.begin(), values.end());return *this;
    }
    size_t size() const noexcept { return bytes().size(); }
    bool empty() const noexcept { return bytes().empty(); }
    const uint8_t* data() const noexcept { return bytes().data(); }
    const_iterator begin() const noexcept { return bytes().begin(); }
    const_iterator end() const noexcept { return bytes().end(); }
    const uint8_t& operator[](size_t index) const noexcept { return bytes()[index]; }
    std::span<const uint8_t> view() const noexcept { return bytes(); }

    // Publish an already immutable logical range without copying or changing
    // its owner/range identity. Mutable operations below detach into private storage.
    void assign(Owner bytes) noexcept { storage_ = std::move(bytes); }

    template<class Iterator> void assign(Iterator first, Iterator last) {
        if constexpr (std::forward_iterator<Iterator>) {
            const auto count = std::distance(first, last);
            if (count >= 0 && size_t(count) <= inline_capacity) {
                Inline replacement;
                std::copy(first, last, replacement.values.begin());
                replacement.count = uint8_t(count);
                storage_ = replacement;
                return;
            }
        }
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) private_bytes->assign(first, last);
        else {
            Bytes replacement(first, last);
            storage_ = std::move(replacement);
        }
    }
    void assign(size_t count, uint8_t value) {
        if (count <= inline_capacity) {
            Inline replacement;
            std::fill_n(replacement.values.begin(), count, value);
            replacement.count = uint8_t(count);
            storage_ = replacement;
            return;
        }
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) private_bytes->assign(count, value);
        else {
            Bytes replacement(count, value);
            storage_ = std::move(replacement);
        }
    }
    void clear() noexcept {
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) private_bytes->clear();
        else storage_ = Inline{};
    }
    void resize(size_t count) {
        if (count <= inline_capacity) {
            Inline replacement;
            const auto current = bytes();
            std::copy_n(current.begin(), std::min(count, current.size()), replacement.values.begin());
            replacement.count = uint8_t(count);
            storage_ = replacement;
            return;
        }
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) private_bytes->resize(count);
        else {
            const auto current=bytes();
            Bytes replacement(current.begin(),current.end());replacement.resize(count);
            storage_ = std::move(replacement);
        }
    }
    void push_back(uint8_t value) {
        if (auto* small = std::get_if<Inline>(&storage_); small && small->count < inline_capacity) {
            small->values[small->count++] = value;
            return;
        }
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) private_bytes->push_back(value);
        else {
            const auto current=bytes();
            Bytes replacement(current.begin(),current.end());replacement.push_back(value);
            storage_ = std::move(replacement);
        }
    }
    uint8_t* writeData() {
        if (auto* small = std::get_if<Inline>(&storage_)) return small->values.data();
        if (!std::holds_alternative<Bytes>(storage_)) {
            const auto current=bytes();
            Bytes replacement(current.begin(),current.end());storage_ = std::move(replacement);
        }
        return std::get<Bytes>(storage_).data();
    }
    void freeze() {
        if (std::holds_alternative<Inline>(storage_)) {
            const auto current = bytes();
            auto shared = std::make_shared<const Bytes>(current.begin(), current.end());
            storage_ = Owner(std::move(shared));
            return;
        }
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) {
            // Allocation precedes the noexcept vector move. Failure leaves the
            // editable value intact; success transfers its allocation verbatim.
            auto shared = std::make_shared<const Bytes>(std::move(*private_bytes));
            storage_ = Owner(std::move(shared));
        } else if (!std::get<Owner>(storage_)) storage_ = Owner(std::make_shared<const Bytes>());
    }
    Owner sharedOwner() const noexcept {
        if (const auto* shared = std::get_if<Owner>(&storage_)) return *shared;
        return {};
    }
    Bytes takeBytes() && {
        if (auto* private_bytes = std::get_if<Bytes>(&storage_)) {
            Bytes result(std::move(*private_bytes));storage_ = Inline{};return result;
        }
        const auto current=bytes();
        Bytes result(current.begin(),current.end());storage_ = Inline{};return result;
    }
    friend bool operator==(const BytePayload& a, const BytePayload& b) noexcept {
        if (const auto* left = std::get_if<Owner>(&a.storage_))
            if (const auto* right = std::get_if<Owner>(&b.storage_); right && *left == *right) return true;
        const auto left=a.bytes(),right=b.bytes();
        return left.size()==right.size() && std::equal(left.begin(),left.end(),right.begin());
    }
};
} // namespace ovr::source
