# Changelog

## [1.3.3] - 2026-12-11

### Fixed
- Retain nested inactive destinations resolved during Save Review when refreshing the live baseline.

## [1.3.2] - 2026-11-12

### Changed
- Use the renamed SimReady `Robot-Body` and `Robotics-Prop` profiles in save-validation tests.

## [1.3.1] - 2026-11-06

### Changed
- Open the tool directly from Tools > Robotics under its section separator.

## [1.3.0] - 2026-11-02

### Added
- Add optional persisted-asset SimReady validation with profile selection and configurable JSON reports after reviewed saves.

### Fixed
- Keep Review Save centered inside the application, including missing-profile and preparation-error states.
- Keep the Needs attention filter visible below SimReady Validation in Review Save.
- Open the report picker in the configured report folder and preserve that location when applying it.
- Keep saved-asset validation running through Kit viewport relationship updates while cancelling on asset edits.

## [1.2.0] - 2026-10-26
### Added
- Feature-agnostic Layer Stack inspector with source-aware inline edits, mapped move/copy, Clear Opinion and undo.
- Interactive profile-guided Save review with per-field destinations, compatible bulk choices, source/destination comparisons and guarded partial-save recovery.
- Host adapters for Nucleus persistence and Kit Save dispatch, including save confirmations before stage replacement or shutdown, over the Kit-independent authoring library.
- Stage Save options for profile-driven or direct native File Save, with a conditional default save profile setting.

### Changed
- Review data edits in a resizable prim tree with shared readable property labels, one Save to column and conditional Needs attention disclosure.
- Preserve an unmatched field's original layer across profile changes; new fields fall back to the profile base. Omit metadata-only and proven unchanged data while carrying metadata with changed attribute specs.
- Keep layer selection and edits responsive through incremental row refresh and batched Save preparation.
- Guard in-place Needs attention saves against storage revisions changed since review.
- Close completed Save reviews after preserving Needs attention edits, including when the transaction has already written their source layer.
- Hold stage replacement and shutdown until layered review and remaining native saves succeed; cancelling review or a failed save preserves the active stage.
- Finish confirmed lifecycle saves without another Kit layer-save confirmation, and reuse the modal window between preparation and review.
- Allow filtered-empty reviews to save retained edits on their authored layers and close after successful persistence.
- Refresh Layer Stack details and selection when entering an editor from a different property.
- Synchronize main-layer saves with Kit's unsaved status while preserving pending edits in other asset layers.

## [1.1.5] - 2026-09-29
### Fixed
- Show a gain-review notice when a successful PhysX conversion creates actuators without authored gains.

## [1.1.4] - 2026-09-28
### Fixed
- Keep dictionary parameters synchronized after repeated key renames, value edits, and row removal.

## [1.1.3] - 2026-09-23
### Fixed
- Give each rule action an independent copy of mutable parameter defaults.

## [1.1.2] - 2026-06-09
### Fixed
- Fix linter errors and missing or incomplete docstrings.

## [1.1.1] - 2026-05-22
### Fixed
- `AssetTransformerWindow._run_actions()` no longer returns silently when the active stage is unsaved, when no actions are configured, when the output directory is unset, or when `AssetTransformerManager.run()` raises. Each failure now opens a modal dialog inside the Asset Transformer window in addition to the existing `carb.log_error` developer-console entry.
- The "unsaved active stage" precheck now shows a terse "Save Stage?" Yes / No / Cancel dialog before doing anything else. Yes routes through Kit's standard save (`omni.kit.window.file.save` — Save As file picker for new stages, in-place save for dirty saved stages) and re-runs the transformer on success. No skips the save and runs the transformer against the current on-disk state. Cancel aborts.
- A cancelled or failed Save (user dismissed the Save As dialog, write failed, etc.) now surfaces an error dialog instead of silently aborting -- the user no longer wonders why Execute Actions appeared to do nothing.
- `AssetTransformerWindow._run_actions()` now inspects `ExecutionReport.results` after a successful manager call and surfaces any per-rule failures (e.g. misconfigured rules that raise from `process_rule`) via the same error dialog. The dialog caps the listed failures at 10 entries with an "...and N more" suffix so a profile with many misconfigured rules cannot overflow the modal.

### Changed
- `AssetTransformerWindow._resolve_input_stage_path()` now returns `(path, error_message)` so the caller can render the specific failure reason in the UI.
- `AssetTransformerWindow._is_active_stage_unsaved()` now returns True for both (a) never-saved stages (`omni.usd.UsdContext.is_new_stage()`) and (b) previously-saved stages with pending in-memory edits (`omni.usd.get_dirty_layers(stage, recursive=True)` non-empty). Case (b) is required because the transformer reads from disk; without it a dirty saved stage would be transformed against the stale on-disk version.
- `AssetTransformerWindow._run_actions()` now invokes the unsaved-stage check before path resolution so it cannot be skipped by any branch in `_resolve_input_stage_path`.
- `AssetTransformerWindow._show_confirmation_dialog()` now accepts optional `confirm_label` and `cancel_label` arguments. Button widths are fixed (`ui.Pixel(120)`) rather than derived from a character-count heuristic that broke under custom fonts, high DPI, and non-Latin glyphs.
- Modal helpers (`_show_save_prompt`, `_show_error_dialog`, `_show_confirmation_dialog`) now share a single `_build_modal_window` factory backed by `_dismiss_active_modal`, which properly destroys any displaced modal (previously the displaced `ui.Window` leaked because no deferred-destroy ever ran for it). Modal displacement also logs a warning so latent collisions are visible.

### Added
- `AssetTransformerWindow._show_error_dialog()` modal helper with a single OK button.
- `AssetTransformerWindow._save_active_stage_and_run(on_saved)` thin wrapper around `omni.kit.window.file.save` that re-invokes `_run_actions()` from its completion callback (and surfaces an error dialog on save failure).
- `AssetTransformerWindow._show_save_prompt(on_yes, on_no)` 3-button modal helper (Yes / No / Cancel) used by the unsaved-stage precheck.
- `AssetTransformerWindow._run_actions_after_precheck()` extracted from `_run_actions()` so both the "stage already saved" path and the Save prompt callbacks share the same pipeline.
- `AssetTransformerWindow._dismiss_active_modal()` / `_build_modal_window()` shared helpers for modal-slot management; modals are now reliably destroyed (not just hidden) when replaced.
- New extension dependency: `omni.kit.window.file` (the Save / Save As implementation already shipped in the standard Isaac Sim app; the dependency is now declared explicitly).

## [1.1.0] - 2026-04-08
### Changed
- Improve Python API documentation (`config/python_api.md` and/or module docstrings).

## [1.0.1] - 2026-02-17
### Changed
- Minor UI workflow improvements

## [1.0.0] - 2026-02-12
### Added
- Created isaacsim.asset.transformer.ui
