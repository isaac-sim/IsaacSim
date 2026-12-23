// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovr/detail/instance_pose.h>
#include <ovr/instance_pose_input.h>
#include <ovr/instance_pose_analysis.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace ovr {
// Committed factors for one fixed placement membership. The application retains
// this owner independently of disposable source readers. Publication and queries
// are serialized by the caller. Local records can
// follow source-group order or be shared independently of placement order.
// Matrices retain the source's double precision and row-vector convention:
// world = local*parent.
class InstanceFactors {
public:
  using Transform = std::array<double,16>;
  using Pose = detail::InstancePose;
  enum class LocalStorage { Matrices, Poses, AuthoredRows, RawAuthoredRows };
  struct Binding { uint32_t parent{}, local{}; };
  struct ParentEdit { uint32_t index{}; Transform value{}; };
  struct LocalEdit { uint32_t index{}; Transform value{}; };
  struct PrototypeEdit { uint32_t index{}; Transform value{}; };
  struct PoseEdit { uint32_t index{}; Pose value{}; };
  struct Version {
    uint64_t owner{}, revision{};
    bool operator==(const Version&) const = default;
  };
  struct Range {
    size_t first{}, count{};
    bool operator==(const Range&) const = default;
  };
  struct PoseBatchGenerator {
    void* context{};
    void (*fill)(void*, size_t batchIndex, std::span<Pose>){};
  };
  using AuthoredOrientation = ovr::AuthoredOrientation;
  struct AuthoredPoseSource {
    // Positions are flat xyz triples. Empty optional arrays supply unit scales
    // or absent orientation; they never mean retaining previous field values.
    // Views may borrow typed arrays or packed source bytes. Their owners must
    // remain alive until prepareAuthoredPoseUpdate returns.
    PoseFloatView positions, scales;
    PoseOrientationView orientations;
  };
  struct AuthoredPoseBatch {
    Range locals;
    uint32_t prototype{};
    AuthoredPoseSource source;
    // One native uint32 source-row index per local, read with memcpy. The byte
    // view permits existing interleaved row maps without an index-list copy.
    std::span<const std::byte> sourceIndices;
    size_t sourceIndexStride{sizeof(uint32_t)}, sourceIndexOffset{};
  };
  // Retained immutable native-endian property bytes. Sharing an owner avoids a
  // second payload copy; callers must not mutate a published backing range.
  // Ordinary shared vectors and allocator-owned slices use the same API.
  using PoseBytes = ImmutableBytes;
  struct PackedPoseSource {
    PoseBytes positions, scales, orientations;
    // Half/Float/Double store native-endian xyzw rows of 8/16/32 bytes.
    PoseOrientationView::Storage orientationStorage{PoseOrientationView::Storage::Float};
    // Optional core-created analyses of these exact immutable allocations.
    // Raw callers need not provide them; mismatches use complete validation.
    PosePropertyAnalysis positionsAnalysis, scalesAnalysis, orientationsAnalysis;
  };
  // Structurally checked immutable inputs. Numerical values are deliberately
  // unevaluated at publication; consumers must validate the rows they use.
  // Kept distinct from PackedPoseSource so validated-source guarantees cannot
  // accidentally be inferred from a raw publication.
  struct RawPoseSource {
    PoseBytes positions, scales, orientations;
    PoseOrientationView::Storage orientationStorage{PoseOrientationView::Storage::Float};
  };
  struct PackedLocalBinding {
    uint32_t source{}, row{}, prototype{};
    bool operator==(const PackedLocalBinding&) const = default;
  };
  struct PackedSourceEdit { uint32_t index{}; PackedPoseSource value; };
  struct RawSourceEdit { uint32_t index{}; RawPoseSource value; };
  enum PackedPoseField : uint8_t { PackedPositions=1, PackedScales=2, PackedOrientations=4 };
  struct PackedSourceChange {
    uint32_t source{}; uint8_t fields{};
    bool operator==(const PackedSourceChange&) const = default;
  };
  struct PackedSourceVersion {
    uint64_t positions{}, scales{}, orientations{};
    bool operator==(const PackedSourceVersion&) const = default;
  };
  struct PackedSourceFacts {
    double maximumPosition{}, maximumScale{1};
    // Native half/float or absent orientations, excluding referenced rows near
    // the original normalization threshold. This is input-domain metadata, not
    // a GPU precision, transform-range or winding certificate.
    bool gpuOrientation{true};
    bool operator==(const PackedSourceFacts&) const = default;
  };
  struct Changes {
    std::vector<Range> parents, locals;
    // Subsets with any changed bytes outside row-vector translation [12..14].
    // These include intermediate edits even when later transactions revert
    // them; absence proves only those bytes unchanged, not world finiteness.
    std::vector<Range> nonTranslationParents, nonTranslationLocals;
    // Typed prototype edits remain prototype records, without expansion into
    // local histories. Consumers use prototypeLocalIndices for dependencies.
    std::vector<Range> prototypes, nonTranslationPrototypes;
    // Whole-property changes, without expanding source rows into canonical
    // poses. locals also conservatively covers all dependent static bindings.
    std::vector<PackedSourceChange> sources;
  };
  struct WorldVersion {
    uint64_t owner{}, parentRevision{}, localRevision{};
    uint32_t placement{};
    uint64_t prototypeRevision{};
    uint64_t sourceRevision{};
    bool operator==(const WorldVersion&) const = default;
  };
  class Transaction {
  public:
    Transaction();
    ~Transaction();
    Transaction(Transaction&&) noexcept;
    Transaction& operator=(Transaction&&) noexcept;
    Transaction(const Transaction&) = delete;
    Transaction& operator=(const Transaction&) = delete;
    bool changed() const;
  private:
    struct Data;
    std::unique_ptr<Data> data_;
    friend class InstanceFactors;
  };

  // History is bounded by committed transactions, not expanded placements.
  explicit InstanceFactors(size_t historyTransactions = 256);
  ~InstanceFactors();
  InstanceFactors(const InstanceFactors&) = delete;
  InstanceFactors& operator=(const InstanceFactors&) = delete;

  Transaction prepareSeed(std::span<const Transform> parents,
                          std::span<const Transform> locals,
                          std::span<const Binding> placements) const;
  Transaction prepareUpdate(std::span<const ParentEdit> parents,
                            std::span<const LocalEdit> locals) const;
  // Typed locals retain source poses/prototypes, without a matrix mirror.
  // New pose/prototype publication requires ordinary RTE/gradual arithmetic.
  // Finite projective/singular sources remain legal and use ordinary fallback
  // when GPU numerical admission rejects them.
  Transaction preparePoseSeed(std::span<const Transform> parents,
                              std::span<const Transform> prototypes,
                              std::span<const Pose> poses,
                              std::span<const Binding> placements) const;
  Transaction preparePoseUpdate(std::span<const ParentEdit>,
                                std::span<const PrototypeEdit>,
                                std::span<const PoseEdit>) const;
  // Generate directly into owned candidate storage. Batches must be nonempty,
  // sorted and disjoint; all ranges are checked before any callback. An empty
  // batch list permits a null filler. Each batch is filled once, synchronously,
  // in input order; its writable span is valid only during that callback and
  // must not be retained. The complete proposed prototype edits apply to every
  // generated pose. Invalid data, callback exceptions, changed owner versions
  // or unsupported callback FP state discard the outer candidate. Independent
  // owner mutations performed by a callback are not rolled back.
  Transaction preparePoseUpdate(std::span<const ParentEdit>,
                                std::span<const PrototypeEdit>,
                                std::span<const Range> batches,
                                PoseBatchGenerator) const;
  // Construct, normalize and validate authored fields directly into an owned
  // transaction. Local ranges must be nonempty, sorted and disjoint. Position
  // storage has 3*N floats; nonempty scales/orientations have 3*N/N elements.
  // Required index views have stride>=4 and offset+4<=stride, and contain every
  // selected uint32 index. All descriptors are checked before constructing any
  // pose; consumed source values and indices are checked before publication.
  // Inputs are borrowed only during prepare. Normalization retains the source's
  // ordered sqrt/divisions and >1e-15 threshold under RTE/gradual arithmetic.
  Transaction prepareAuthoredPoseUpdate(std::span<const ParentEdit>,
                                        std::span<const PrototypeEdit>,
                                        std::span<const AuthoredPoseBatch>) const;
  // Retain authored rows once and bind them to shared prototypes. Positions
  // require 3*N floats; empty optional arrays mean unit scale/absent orientation.
  // Row count, source membership and local bindings are fixed until reseeding.
  // Source edits replace complete descriptors, sharing unchanged properties.
  // Exact-byte restamps are no-ops; changed properties conservatively invalidate
  // all source dependents. No normalized-pose or local-matrix mirror is kept.
  // All position/scale rows must be finite; quaternion finiteness is required
  // only for rows referenced by local bindings. Source creation/edits require
  // RTE/gradual arithmetic, as for canonical poses. Generic pose edits convert
  // packed storage to canonical poses; generic local edits convert to matrices.
  Transaction preparePackedPoseSeed(std::span<const Transform> parents,
                                    std::span<const Transform> prototypes,
                                    std::span<const PackedPoseSource> sources,
                                    std::span<const PackedLocalBinding> locals,
                                    std::span<const Binding> placements) const;
  Transaction preparePackedPoseUpdate(std::span<const ParentEdit>,
                                      std::span<const PrototypeEdit>,
                                      std::span<const PackedSourceEdit>) const;
  // Same ownership, shape, membership and history rules as packed sources,
  // without numerical array scans or source-thread FP side effects. Parents
  // and prototypes remain finite. GPU consumers mask invalid numerical rows;
  // exact CPU queries validate the rows requested. New immutable allocations
  // count as edits without comparing their payloads. Equal owner/range/encoding
  // is a no-op. Use validateAuthoredSources before consumers requiring the
  // complete validated numerical domain, including unused position/scale rows.
  Transaction prepareRawPoseSeed(std::span<const Transform> parents,
                                 std::span<const Transform> prototypes,
                                 std::span<const RawPoseSource> sources,
                                 std::span<const PackedLocalBinding> locals,
                                 std::span<const Binding> placements) const;
  Transaction prepareRawPoseUpdate(std::span<const ParentEdit>,
                                   std::span<const PrototypeEdit>,
                                   std::span<const RawSourceEdit>) const;
  // All publication validation/allocation happens in prepare. Rejects stale, consumed or
  // foreign transactions without writes; a successful commit cannot throw.
  bool commit(Transaction&&) noexcept;
  void seed(std::span<const Transform> parents, std::span<const Transform> locals,
            std::span<const Binding> placements);
  bool update(std::span<const ParentEdit> parents, std::span<const LocalEdit> locals);
  void seedPoses(std::span<const Transform> parents,std::span<const Transform> prototypes,
                 std::span<const Pose> poses,std::span<const Binding> placements);
  bool updatePoses(std::span<const ParentEdit>,std::span<const PrototypeEdit>,std::span<const PoseEdit>);

  size_t size() const;
  size_t parentCount() const;
  size_t localCount() const;
  bool empty() const { return size() == 0; }
  Version version() const;
  LocalStorage localStorage() const;
  // Borrowed table spans must not be retained across a successful update.
  // Complete pose updates may replace the underlying allocation.
  std::span<const Transform> parents() const;
  // Inactive storage accessors return empty spans. Generic nonempty LocalEdit
  // updates on a typed owner atomically convert it to matrix storage, requiring
  // complete history recovery even when the supplied matrix bytes are equal.
  std::span<const Transform> locals() const;
  std::span<const Transform> prototypes() const;
  std::span<const Pose> poses() const;
  std::span<const PackedPoseSource> packedSources() const;
  // Byte descriptors for either raw or validated authored storage. These make
  // no numerical claim. The validated accessors above/below are empty for raw
  // storage, even after an explicitly requested validation succeeds.
  size_t packedSourceCount() const;
  RawPoseSource packedSourceBytes(size_t source) const;
  std::span<const PackedLocalBinding> packedLocalBindings() const;
  std::span<const PackedSourceVersion> packedSourceVersions() const;
  std::span<const PackedSourceFacts> packedSourceFacts() const;
  // Lazy, versioned validation of a raw snapshot. No expanded pose/matrix
  // mirror is created. Throws before marking the snapshot validated; success
  // does not change source history, ownership, or the raw publication policy.
  void validateAuthoredSources() const;
  // Hold this token while retaining a packed GPU layout. Replacement creates a
  // new identity even if counts/mapping match and allocations reuse addresses;
  // property, parent and prototype edits preserve it. Inactive storage is null.
  std::shared_ptr<const void> packedLayoutIdentity() const;
  // Reconstruct typed locals under their sealed RTE/gradual source semantics,
  // restoring caller FP controls/flags. world() applies the parent afterwards
  // in the caller's ordinary arithmetic environment, as for matrix storage.
  Transform localMatrix(size_t local) const;
  // Sorted unique local IDs, independent of placement membership and order.
  // Spans remain valid until the next successful update affecting this table.
  std::span<const uint32_t> prototypeLocalIndices(uint32_t prototype) const;
  std::span<const uint32_t> sourceLocalIndices(uint32_t source) const;
  std::span<const uint32_t> parentIndices() const;
  std::span<const uint32_t> localIndices() const;
  // False requests complete recovery after replacement, history expiry or an
  // owner mismatch. Parent/local ranges address their independent record tables;
  // edits are never expanded into the placements sharing those factors.
  bool changesSince(Version, Changes&) const;

  // CPU worlds are derived only when requested. The caller can reuse its
  // existing world storage; no second N-world cache is allocated here. Factors
  // must be finite; raw numerical inputs and overflow in their product are
  // rejected at resolution. GPU consumers apply their own per-row validity.
  Transform world(size_t placement) const;
  WorldVersion worldVersion(size_t placement) const;
  bool resolveWorld(size_t placement, WorldVersion& cached,
                    std::span<double,16> destination) const;
private:
  Transaction preparePackedPoseSeedImpl(std::span<const Transform>,
                                       std::span<const Transform>,
                                       std::span<const PackedPoseSource>,
                                       std::span<const PackedLocalBinding>,
                                       std::span<const Binding>, bool raw) const;
  Transaction preparePackedPoseUpdateImpl(std::span<const ParentEdit>,
                                         std::span<const PrototypeEdit>,
                                         std::span<const PackedSourceEdit>, bool raw) const;
  Transaction preparePoseUpdateImpl(std::span<const ParentEdit>,
                                   std::span<const PrototypeEdit>,
                                   std::span<const PoseEdit>,
                                   std::span<const Range>, PoseBatchGenerator,
                                   bool generated,
                                   std::span<const AuthoredPoseBatch> authored = {}) const;
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr
