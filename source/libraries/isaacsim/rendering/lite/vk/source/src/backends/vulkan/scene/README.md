# GPU scene updates

Eligible non-lit provider frames already compose retained parent/local factors on
GPU. `frame_submission.cpp` selects this path after precision admission and
consumer checks; lit captures, transparent ordering, motion, outlines and other
unqualified CPU consumers keep current CPU world resolution. Eligible typed
PointInstancer updates also prepare their local transforms on GPU. See the
[current application measurements](../../../../docs/cpu-scene-current.md).

## Authority, changes and buffers

Core `InstanceFactors` owns parents and either local matrices or typed poses with
shared prototypes, placement bindings and bounded edit history. Typed storage has
no CPU local-matrix mirror. `InstanceTransformSource` adds the ordinary-instance prefix, the
canonical placement map and lazy CPU world resolution. Reading a version or edit
range does not construct worlds. CPU queries resolve only requested placements;
eligible provider refreshes defer bulk world publication.

`TransformClassState` caches winding, inverse/error bounds and geometry-dependent
admission in 64-placement leaves. Parent edits reuse unchanged local bounds.
Ordinary reads remain the fallback for singular, projective, ill-conditioned,
unsupported or over-budget inputs. The current strict position policy limits
additional composition error to 1e-5 times a conservative transformed extent,
before the final FP32 coefficient rounding. This is not a pixel-identity promise.

`InstanceFactorUploads` owns shared device factor and local-index tables, with
independent destination provenance for three frame slots. Parent changes schedule
dependent ranges; local changes schedule mapped placements. Stable admission does
not rescan the whole placement map. Successful submission publishes revisions;
abort, missed history and changed allocation generations force recovery. Owners
stay alive until all referencing slots retire. Unchanged frames schedule no work.

`InstanceTableUpdates` excludes GPU-owned matrix rows from CPU uploads, including
initialization and retry. Returning rows to CPU authority publishes their current
worlds even if source versions are unchanged. Material tails remain CPU-owned.

## Matrix composition

`InstanceTransforms` consumes parent/local tables plus independent local indices
and writes the existing packed FP32 world-matrix prefix. Mappings can be shared or
permuted; a parent is uniform within each scheduled range. Unscheduled rows and
material tails remain untouched.

Each resident factor uses 96 linear bytes plus 32 translation bytes in separate
streams. Baseline input contains high/low FP32 components. Strict mode on
little-endian hosts uploads original binary64 words and decodes them in the
shader; other byte orders retain CPU encoding. No shader float64/int64, CUDA,
subgroup operation or vendor extension is required.

Strict arithmetic uses RTE, signed exceptional-value preservation and explicit
NoContraction operations. Components below 2^-40 are dropped with bounded error;
components above 2^40 require fallback. The certified operand grid avoids
nonzero subnormal intermediates. The SPIR-V verifier checks these requirements.
The older baseline arithmetic has its own conservative admission bounds.

The caller retires a descriptor slot before preparing it and retains its buffers
until submission completes. Writable ranges cannot alias other bindings; status
requires storage/transfer-destination usage and four-byte alignment. Barriers
cover preceding transfers/readers and subsequent compute/graphics consumers.
Failure bits preserve the affected matrix. CPU admission must establish safety
before rendering: late status readback cannot repair an already consumed result.

## GPU pose preparation

`InstancePoseTransforms` prepares locals for normal eligible provider submissions.
It accepts 64-byte poses containing position, scale, normalized quaternion and
prototype ID. Prototypes are shared affine binary64 matrices. Missing orientation
is explicit; the GPU does not repeat quaternion normalization.

Changed poses produce cached encoded local factors through pair-valued arithmetic.
Every reusable coefficient is renormalized, range checked and truncated back to
the certified operand domain. `instance_pose_bounds.cpp` bounds the complete
construction against ordinary CPU `P*S*R*T`, including prototype offsets and
truncation. Its results feed the existing world-product admission. Parent-only
motion reuses generated locals without rerunning pose preparation.

A preparation pass clears submission status once. Chained world composition uses
`record(..., clearStatus=false)`, retains that status and suppresses all world
writes if preparation failed. Invalid pose lanes leave their entire local record
untouched. These status checks supplement numerical admission; they do not replace
it.

Public source collection retains typed records when source arithmetic is qualified.
Normalization and ordinary CPU fallback share `instance_pose_source.cpp`. Lazy
local reconstruction restores the source RTE/gradual environment, while subsequent
world composition retains caller semantics. Unsupported source modes use ordinary
matrix storage. Generic matrix edits retire typed provenance atomically.

Prototype revisions participate in local-to-placement dependencies and lazy world
stamps. Group qualification runs once per changed 64-placement leaf, using cached
prototype bounds. The uploader copies changed poses and prototypes, prepares only
affected admitted locals, then composes dependent worlds. Three-slot ownership,
abort/retry and history-expiry recovery apply to both representations. World-buffer
replacement does not force unchanged locals to be prepared again. Pipelines are
created lazily through the existing persistent Vulkan pipeline cache.

Normal public-source refresh compares its expected factor version in constant time.
Unexpected external mutations invalidate finite-world envelopes; ambiguous typed
overrides recover once through ordinary matrices. Lost history validates membership
before reuse, and eager snapshot consumers receive a complete placement delta.

## Validation and measurement

- `instance_pose_bounds_check`: CPU arithmetic modes, exclusions, grouped bounds
  and source-domain validation.
- `instance_pose_transforms_check`: independent CPU construction, bounded errors,
  sparse/shared inputs, three slots, malformed-input recovery, untouched-memory
  guards and preparation-to-world chaining. `--benchmark COUNT` caps the count at
  131,072 and reports CPU analysis separately from GPU timestamps.
- `instance_transforms_gpu_check`: generic and strict composition, raw versus
  encoded input, cancellation, winding, mapping and sparse writes.
- `instance_factor_uploads_check`: retained upload histories, three frame slots,
  retry, allocation lifetime and both encoded/raw transport.
- `instance_pose_uploads_check`: typed prototype/pose changes, sparse admission,
  parent-only reuse, three in-flight submissions and representation recovery.

Kernel measurements exclude source reads, initial uploads, renderer work and
presentation. They are not native-step or Viewer FPS measurements. Current
qualification uses Linux/A6000; physical AMD/Intel, Windows and Metal remain
outstanding. Historical measurements and scene checks live in the linked CPU
measurement document rather than serving as current integration status here.
