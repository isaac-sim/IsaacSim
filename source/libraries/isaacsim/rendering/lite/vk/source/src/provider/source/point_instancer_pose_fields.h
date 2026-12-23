// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_attribute_view.h"
#include <ovr/instance_pose_input.h>
#include <ovr/instance_pose_analysis.h>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace ovr::source {
// Immutable pose payloads share their exact raw source bytes with read evidence.
// Cached views never borrow a live SDK group or the mutable source snapshot.
class PointFloatProperty {
public:
    PointFloatProperty() = default;
    explicit PointFloatProperty(std::shared_ptr<const SceneAttribute> attribute,
            PosePropertyAnalysis analysis = {})
        : attribute_(std::move(attribute)),analysis_(std::move(analysis)) {
        if (!attribute_) return;
        if (!attribute_->is_array || attribute_->dtype.code != kDLFloat ||
            attribute_->dtype.bits != 32 || attribute_->dtype.lanes != 3)
            throw std::invalid_argument("Invalid retained point vector storage");
        view_ = PoseFloatView::fromBytes(std::as_bytes(std::span(attribute_->bytes)));
    }
    PoseFloatView view() const noexcept { return view_; }
    size_t size() const noexcept { return view_.size(); }
    bool empty() const noexcept { return view_.empty(); }
    float operator[](size_t index) const { return view_[index]; }
    float at(size_t index) const {
        if (index >= size()) throw std::out_of_range("Point vector component outside property");
        return (*this)[index];
    }
    std::span<const std::byte> bytes() const noexcept { return view_.bytes(); }
    const std::shared_ptr<const SceneAttribute>& attribute() const noexcept { return attribute_; }
    const PosePropertyAnalysis& analysis() const noexcept { return analysis_; }
    void swap(PointFloatProperty& other) noexcept {
        attribute_.swap(other.attribute_);std::swap(view_,other.view_);std::swap(analysis_,other.analysis_);
    }
    friend bool operator==(const PointFloatProperty& a,const PointFloatProperty& b) {
        if (a.size()!=b.size()) return false;
        for (size_t i=0;i<a.size();++i) if (a[i]!=b[i]) return false;
        return true;
    }
private:
    std::shared_ptr<const SceneAttribute> attribute_;
    PoseFloatView view_;
    PosePropertyAnalysis analysis_;
};

class PointOrientationProperty {
public:
    PointOrientationProperty() = default;
    explicit PointOrientationProperty(std::shared_ptr<const SceneAttribute> attribute,
            std::shared_ptr<const std::vector<AuthoredOrientation>> decoded = {},
            PosePropertyAnalysis analysis = {})
        : attribute_(std::move(attribute)),decoded_(std::move(decoded)),analysis_(std::move(analysis)) {
        if (!attribute_) {
            if (decoded_) throw std::invalid_argument("Missing retained orientation source");
            return;
        }
        if (!attribute_->is_array || attribute_->dtype.code != kDLFloat ||
            attribute_->dtype.lanes != 4 ||
            (attribute_->dtype.bits != 16 && attribute_->dtype.bits != 32))
            throw std::invalid_argument("Invalid retained orientation storage");
        const auto bytes=std::as_bytes(std::span(attribute_->bytes));
        view_=attribute_->dtype.bits==16 ? PoseOrientationView::fromHalfBytes(bytes)
                                        : PoseOrientationView::fromFloatBytes(bytes);
        if (decoded_) {
            if (decoded_->size()!=view_.size())
                throw std::invalid_argument("Retained orientation decode count mismatch");
            view_=PoseOrientationView(std::span<const AuthoredOrientation>(*decoded_));
        }
    }
    PoseOrientationView view() const noexcept { return view_; }
    size_t size() const noexcept { return view_.size(); }
    bool empty() const noexcept { return view_.empty(); }
    AuthoredOrientation operator[](size_t index) const { return view_[index]; }
    AuthoredOrientation at(size_t index) const {
        if (index>=size()) throw std::out_of_range("Point orientation outside property");
        return (*this)[index];
    }
    std::span<const std::byte> bytes() const noexcept { return view_.bytes(); }
    const std::shared_ptr<const SceneAttribute>& attribute() const noexcept { return attribute_; }
    const PosePropertyAnalysis& analysis() const noexcept { return analysis_; }
    void swap(PointOrientationProperty& other) noexcept {
        attribute_.swap(other.attribute_);decoded_.swap(other.decoded_);std::swap(view_,other.view_);
        std::swap(analysis_,other.analysis_);
    }
    friend bool operator==(const PointOrientationProperty& a,const PointOrientationProperty& b) {
        if (a.size()!=b.size()) return false;
        for (size_t i=0;i<a.size();++i) if (a[i]!=b[i]) return false;
        return true;
    }
private:
    std::shared_ptr<const SceneAttribute> attribute_;
    // Exceptional read environments keep the original eager conversion and its
    // frozen values/flags. Raw evidence still shares attribute_ in this case.
    std::shared_ptr<const std::vector<AuthoredOrientation>> decoded_;
    PoseOrientationView view_;
    PosePropertyAnalysis analysis_;
};
} // namespace ovr::source
