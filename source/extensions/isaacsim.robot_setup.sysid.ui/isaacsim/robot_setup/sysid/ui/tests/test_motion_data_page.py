# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import omni.kit.app
import omni.kit.test
import omni.ui as ui
from isaacsim.robot_setup.sysid.contracts.trajectory import TrajectoryDataset
from isaacsim.robot_setup.sysid.ingest.trajectory_segments import TelemetryChunkRunSpec, build_trajectory_chunks
from isaacsim.robot_setup.sysid.ui.motion_data_page import (
    _MOTION_DATA_CHECKS,
    SEGMENT_MINIMUM_SECONDS,
    MotionDataPage,
    MotionDataState,
    MotionDataStatus,
    RemoveMotionSegmentsCommand,
    TelemetrySource,
    _offset_surface_style,
    _segment_surface_style,
    motion_data_validation_results,
    release_shared_samples,
    segment_span,
)


def _loaded_state(**changes) -> MotionDataState:
    values = {
        "source_type": TelemetrySource.CSV,
        "source_path": "/data/run.csv",
        "mapping_path": "/data/mapping.json",
        "loaded_start_time": 0.0,
        "loaded_end_time": 12.5,
        "loaded": True,
        "segments": [
            TelemetryChunkRunSpec(
                name="Train 1",
                role="train",
                start=0.0,
                end=10.0,
            ),
            TelemetryChunkRunSpec(
                name="Validation 1",
                role="validation",
                start=10.0,
                end=12.5,
            ),
        ],
        "selected_segments": {0},
    }
    values.update(changes)
    return MotionDataState(**values)


class TestMotionDataState(omni.kit.test.AsyncTestCase):
    async def test_segment_surface_style_is_shared_by_role_and_state(self) -> None:
        training = _segment_surface_style("train")
        validation = _segment_surface_style("validation")
        selected = _segment_surface_style("train", selected=True)
        hovered = _segment_surface_style("train", hovered=True)

        self.assertNotEqual(
            training["background_color"],
            validation["background_color"],
        )
        self.assertNotEqual(
            selected["background_color"],
            training["background_color"],
        )
        self.assertEqual(selected["border_width"], 2)
        self.assertEqual(selected["border_color"], 0xFFFFFFFF)
        self.assertNotEqual(
            hovered["background_color"],
            training["background_color"],
        )

    async def test_offset_surface_style_has_no_separate_outline(self) -> None:
        style = _offset_surface_style()

        self.assertTrue(style["background_color"])
        self.assertEqual(style["border_width"], 0)
        self.assertEqual(style["border_radius"], 0)

    async def test_empty_state_has_no_source_path(self) -> None:
        self.assertIs(MotionDataState().status, MotionDataStatus.EMPTY)

    async def test_source_is_not_ready_until_loaded(self) -> None:
        not_loaded = MotionDataState(source_path="/data/run.csv")

        self.assertIs(not_loaded.status, MotionDataStatus.LOADED)

    async def test_validation_error_overrides_other_states(self) -> None:
        state = _loaded_state(validation_error="Invalid telemetry")

        self.assertIs(state.status, MotionDataStatus.INVALID)

    async def test_loaded_segments_are_ready(self) -> None:
        self.assertIs(_loaded_state().status, MotionDataStatus.READY)

    async def test_loaded_source_without_segments_is_not_ready(self) -> None:
        incomplete = _loaded_state(segments=[], selected_segments=set())

        self.assertIs(incomplete.status, MotionDataStatus.LOADED)

    async def test_changed_alignment_requires_reload(self) -> None:
        state = _loaded_state(needs_reload=True)

        self.assertIs(state.status, MotionDataStatus.LOADED)

    async def test_ctrl_selection_and_mixed_values(self) -> None:
        state = _loaded_state()

        state.select_segment(1, additive=True)

        self.assertEqual(state.selected_segments, {0, 1})
        self.assertEqual(state.mixed_value("role"), ("train", True))
        self.assertEqual(state.play_position, 0.0)

    async def test_training_segment_label_orders_time_title_and_weight(self) -> None:
        segment = TelemetryChunkRunSpec(
            name="sine_sweep",
            role="train",
            start=0.0,
            end=0.8,
            weight=0.75,
        )

        self.assertEqual(
            MotionDataPage._segment_tooltip(0, segment),
            "0.80 sec\nsine_sweep\nWt: .75",
        )

    async def test_mapping_is_optional_for_lerobot(self) -> None:
        state = MotionDataState(source_type=TelemetrySource.LEROBOT)

        self.assertEqual(state.mapping_path, "")

    async def test_numeric_edits_reject_values_outside_useful_bounds(self) -> None:
        state = _loaded_state(command_alignment_seconds=1.0, play_position=5.0)
        page = MotionDataPage(state, rebuild=lambda: None)

        page._set_command_offset(-1.0)
        self.assertEqual(state.command_alignment_seconds, 1.0)
        page._set_command_offset(61.0)
        self.assertEqual(state.command_alignment_seconds, 1.0)

        page._set_play_position(-1.0)
        self.assertEqual(state.play_position, 0.0)
        page._set_play_position(20.0)
        self.assertEqual(state.play_position, 12.5)

        page._set_selected("weight", -1.0)
        self.assertEqual(state.segments[0].weight, 1.0)
        page._set_selected("weight", 0.5)
        self.assertEqual(state.segments[0].weight, 0.5)
        page._set_selected("weight", 2.0)
        self.assertEqual(state.segments[0].weight, 0.5)

    async def test_file_picker_prefers_field_path_then_last_selected_directory(self) -> None:
        with TemporaryDirectory() as first, TemporaryDirectory() as second:
            state = MotionDataState(source_path=str(Path(first) / "run.csv"))
            page = MotionDataPage(state, rebuild=lambda: None)
            page._last_file_picker_directory = Path(second)

            # The page resolves the folder, which expands a Windows short name.
            self.assertEqual(
                page._file_picker_initial_directory("source_path").resolve(),
                Path(first).resolve(),
            )
            state.source_path = ""
            self.assertEqual(
                page._file_picker_initial_directory("source_path").resolve(),
                Path(second).resolve(),
            )

    async def test_compact_validation_results_use_real_check_messages(self) -> None:
        passes = tuple(check.pass_label for check in _MOTION_DATA_CHECKS[:4])

        results = motion_data_validation_results(_loaded_state(checks=passes))

        self.assertEqual(sum(result.passed for result in results), 4)
        self.assertEqual(results[0].label, "Files loaded")
        self.assertEqual(
            results[0].message,
            "The motion data and segment files loaded successfully.",
        )
        self.assertFalse(results[-1].passed)
        self.assertEqual(results[-1].label, "Validation holdout missing")

    async def test_failed_alignment_check_names_the_offset_to_enter(self) -> None:
        """The offset to enter is the current one plus the delay measured on the loaded data."""
        state = _loaded_state(
            command_alignment_seconds=0.1,
            detected_command_lag_seconds=0.436,
            suggested_command_alignment_seconds=0.4361,
        )

        alignment = next(
            result for result in motion_data_validation_results(state) if result.key == "command-alignment"
        )

        self.assertFalse(alignment.passed)
        self.assertEqual(
            alignment.message,
            "The measured response trails the command by 0.436 sec. Set Command Offset to 0.53610.",
        )

        unmeasured = motion_data_validation_results(_loaded_state())
        self.assertEqual(
            next(result for result in unmeasured if result.key == "command-alignment").message,
            "The measured response is delayed relative to the command signal.",
        )

    async def test_each_check_is_reported_once(self) -> None:
        """A check is one row of the validation report, whether it passed or failed."""
        every_pass = tuple(check.pass_label for check in _MOTION_DATA_CHECKS)
        for state in (_loaded_state(), _loaded_state(checks=every_pass), _loaded_state(checks=every_pass * 2)):
            results = motion_data_validation_results(state)
            self.assertEqual(len({result.key for result in results}), len(results))
            self.assertEqual(len({result.label for result in results}), len(results))
            self.assertEqual(len(results), len(_MOTION_DATA_CHECKS))

    async def test_collapsing_the_source_section_rebuilds_the_page(self) -> None:
        rebuilds: list[bool] = []
        page = MotionDataPage(
            _loaded_state(),
            rebuild=lambda: rebuilds.append(True),
        )

        page._on_source_collapsed(True)

        self.assertFalse(page._source_expanded)
        self.assertEqual(rebuilds, [True])


def _widgets(widget: ui.Widget, kind: type) -> list[ui.Widget]:
    """Return every widget of one kind under ``widget``, depth first."""
    found = []
    for child in ui.Inspector.get_children(widget):
        if isinstance(child, kind):
            found.append(child)
        found.extend(_widgets(child, kind))
    return found


class MotionDataSourceWordingTests(omni.kit.test.AsyncTestCase):
    """Labels of the Source section, and the text that does not fit on one line."""

    _LONG_PATH = "/data/recordings/2026/franka/" + "nested_directory/" * 8 + "bag_0.mcap"
    _ERROR = "Could not load the motion data: " + "the mapping names a channel the recording does not have; " * 6

    async def setUp(self) -> None:
        self._window = ui.Window("sysid_motion_data_wording_test", width=1000, height=900)

    async def tearDown(self) -> None:
        self._window.destroy()
        self._window = None

    async def _build(self, state: MotionDataState) -> MotionDataPage:
        page = MotionDataPage(state, rebuild=lambda: None, on_load=lambda: None)
        self.addCleanup(page.cleanup)
        with self._window.frame:
            page.build()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        return page

    async def test_source_labels_use_the_windows_title_case(self) -> None:
        await self._build(MotionDataState(source_path=self._LONG_PATH))

        labels = [label.text for label in _widgets(self._window.frame, ui.Label)]
        self.assertIn("Source Type", labels)
        self.assertNotIn("Source type", labels)
        buttons = [button.text for button in _widgets(self._window.frame, ui.Button)]
        self.assertIn("Load Data", buttons)

    async def test_loaded_data_is_reloaded_not_re_loaded(self) -> None:
        page = MotionDataPage(_loaded_state(), rebuild=lambda: None, on_load=lambda: None)
        with self._window.frame:
            with ui.HStack():
                page._build_load_button()

        self.assertEqual([button.text for button in _widgets(self._window.frame, ui.Button)], ["Reload Data"])

    async def test_a_clipped_path_is_readable_in_the_fields_tooltip(self) -> None:
        state = MotionDataState(source_path=self._LONG_PATH, manifest_path="/data/segments.json")
        await self._build(state)

        fields = {field.model.get_value_as_string(): field for field in _widgets(self._window.frame, ui.StringField)}
        self.assertEqual(fields[self._LONG_PATH].tooltip, self._LONG_PATH)
        self.assertEqual(fields["/data/segments.json"].tooltip, "/data/segments.json")

        # The tooltip follows the path as it is edited.
        edited = self._LONG_PATH.replace("bag_0", "bag_1")
        fields[self._LONG_PATH].model.set_value(edited)
        self.assertEqual(state.source_path, edited)
        self.assertEqual(fields[self._LONG_PATH].tooltip, edited)

    async def test_a_long_load_error_is_elided_with_the_full_text_in_its_tooltip(self) -> None:
        await self._build(MotionDataState(source_path="/data/run.csv", validation_error=self._ERROR))

        errors = [
            label for label in _widgets(self._window.frame, ui.Label) if label.identifier == "motion_data_load_error"
        ]
        self.assertEqual(len(errors), 1)
        self.assertEqual(errors[0].text, self._ERROR)
        self.assertTrue(errors[0].elided_text)
        self.assertEqual(errors[0].tooltip, self._ERROR)


class SegmentSpanTests(omni.kit.test.AsyncTestCase):
    async def test_span_runs_from_the_earliest_start_to_the_latest_end(self) -> None:
        segments = [
            TelemetryChunkRunSpec(name="B", role="validation", start=40.0, end=55.0),
            TelemetryChunkRunSpec(name="A", role="train", start=10.0, end=25.0),
        ]

        self.assertEqual(segment_span(segments), (10.0, 55.0))

    async def test_no_usable_segment_has_no_span(self) -> None:
        empty = TelemetryChunkRunSpec(name="A", role="train", start=10.0, end=10.0)

        self.assertIsNone(segment_span([]))
        self.assertIsNone(segment_span([empty]))


class MotionDataSegmentEditingTests(omni.kit.test.AsyncTestCase):
    """Segments can be split, re-timed, and removed without reloading the recording."""

    def _state(self) -> MotionDataState:
        return MotionDataState(
            loaded=True,
            loaded_start_time=100.0,
            loaded_end_time=200.0,
            segments=[TelemetryChunkRunSpec(name="", role="train", start=100.0, end=200.0)],
            selected_segments={0},
            checks=("Files loaded",),
        )

    async def test_split_creates_a_holdout_once_one_half_validates(self) -> None:
        state = self._state()
        self.assertTrue(state.split_segment(0, 160.0))
        self.assertEqual(
            [(segment.name, segment.start, segment.end) for segment in state.segments],
            [("Train 1 A", 100.0, 160.0), ("Train 1 B", 160.0, 200.0)],
        )
        self.assertEqual(state.selected_segments, {1})
        self.assertNotIn("Validation holdout configured", state.checks)

        state.segments[1] = replace(state.segments[1], role="validation")
        state.refresh_holdout_check()
        self.assertIn("Validation holdout configured", state.checks)
        self.assertIn("Files loaded", state.checks)

        state.segments[1] = replace(state.segments[1], role="train")
        state.refresh_holdout_check()
        self.assertNotIn("Validation holdout configured", state.checks)

    async def test_a_holdout_split_on_a_sample_does_not_share_it(self) -> None:
        """A split at a sample time must not leave that sample in both the training and the held-out half."""
        times = 100.0 + np.arange(0.0, 100.0 + 1e-9, 0.5)
        columns = np.zeros((times.shape[0], 1))
        trajectory = TrajectoryDataset(times=times, positions=columns, velocities=columns, commands=columns)
        state = self._state()
        state.split_segment(0, 160.0)

        # Two training halves may meet on a sample.
        self.assertFalse(release_shared_samples(state.segments, times))

        state.segments[1] = replace(state.segments[1], role="validation")
        self.assertTrue(release_shared_samples(state.segments, times))
        self.assertEqual((state.segments[0].end, state.segments[1].start), (160.0, 160.5))
        chunks = build_trajectory_chunks(trajectory, state.segments, require_train=True, reject_overlaps=True)
        self.assertEqual([chunk.sample_count for chunk in chunks], [121, 80])
        # Nothing is left to move, and segments that meet between samples are left alone.
        self.assertFalse(release_shared_samples(state.segments, times))
        between = [replace(state.segments[0], end=160.2), replace(state.segments[1], start=160.2)]
        self.assertFalse(release_shared_samples(between, times))

    async def test_split_outside_the_segment_uses_its_midpoint(self) -> None:
        state = self._state()
        self.assertTrue(state.split_segment(0, 5.0))
        self.assertEqual(state.segments[0].end, 150.0)
        self.assertEqual(state.play_position, 150.0)

    async def test_split_rejects_a_segment_too_short_to_divide(self) -> None:
        state = self._state()
        state.segments[0] = replace(state.segments[0], end=100.0 + 1.5 * SEGMENT_MINIMUM_SECONDS)
        self.assertFalse(state.split_segment(0, 100.1))
        self.assertEqual(len(state.segments), 1)

    async def test_bounds_stay_inside_the_recording_and_clear_of_neighbors(self) -> None:
        state = self._state()
        state.split_segment(0, 160.0)
        # A start before the recording clamps to its first sample, which is where the segment already is.
        self.assertFalse(state.set_segment_bounds(0, start=50.0))
        self.assertEqual(state.segments[0].start, 100.0)
        self.assertTrue(state.set_segment_bounds(0, start=120.0, end=140.0))
        # The first segment's end cannot pass the start of the second one.
        self.assertTrue(state.set_segment_bounds(0, end=190.0))
        self.assertEqual(state.segments[0].end, 160.0)
        self.assertFalse(state.set_segment_bounds(1, start=130.0))
        self.assertEqual(state.segments[1].start, 160.0)
        self.assertTrue(state.set_segment_bounds(1, start=170.0, end=500.0))
        self.assertEqual((state.segments[1].start, state.segments[1].end), (170.0, 200.0))
        # An edit that would invert or collapse the segment is refused.
        self.assertFalse(state.set_segment_bounds(1, end=170.0))
        self.assertFalse(state.set_segment_bounds(1, start=float("nan")))
        self.assertEqual((state.segments[1].start, state.segments[1].end), (170.0, 200.0))

    async def test_remove_keeps_at_least_one_segment(self) -> None:
        state = self._state()
        self.assertFalse(state.remove_selected_segments())
        state.split_segment(0, 160.0)
        state.segments[1] = replace(state.segments[1], role="validation")
        state.refresh_holdout_check()
        self.assertTrue(state.remove_selected_segments())
        self.assertEqual([segment.name for segment in state.segments], ["Train 1 A"])
        self.assertEqual(state.selected_segments, {0})
        self.assertNotIn("Validation holdout configured", state.checks)

    async def test_remove_command_restores_segments_on_undo(self) -> None:
        state = self._state()
        state.split_segment(0, 160.0)
        state.selected_segments = {1}
        changes: list[int] = []
        command = RemoveMotionSegmentsCommand(
            state,
            on_changed=lambda current: changes.append(len(current.segments)),
            rebuild=lambda: None,
        )

        self.assertTrue(command.do())
        self.assertEqual(len(state.segments), 1)
        command.undo()

        self.assertEqual(len(state.segments), 2)
        self.assertEqual(state.selected_segments, {1})
        self.assertEqual(changes, [1, 2])


class MotionDataSourceDefaultTests(omni.kit.test.AsyncTestCase):
    """The state tiles of the Source controls compare with, and reset to, the source a new session starts from."""

    async def setUp(self) -> None:
        self._window = ui.Window("sysid_motion_data_defaults_test", width=1000, height=900)
        self._rebuilds: list[bool] = []

    async def tearDown(self) -> None:
        self._window.destroy()
        self._window = None

    async def _build(self, state: MotionDataState, defaults: MotionDataState | None = None) -> MotionDataPage:
        page = MotionDataPage(state, rebuild=lambda: self._rebuilds.append(True), defaults=defaults)
        self.addCleanup(page.cleanup)
        with self._window.frame:
            page.build()
        for _ in range(5):
            await omni.kit.app.get_app().next_update_async()
        return page

    async def test_source_controls_show_a_change_from_the_default_and_reset_to_it(self) -> None:
        defaults = MotionDataState(source_path="/sample/telemetry.csv", manifest_path="/sample")
        state = MotionDataState(
            source_type=TelemetrySource.MCAP,
            source_path="/data/run.mcap",
            mapping_path="/data/mapping.json",
            manifest_path="/sample",
        )
        page = await self._build(state, defaults)
        controls = page._source_controls
        # The recording is loaded after the page was built.
        state.loaded = True
        state.segments.append(TelemetryChunkRunSpec(name="Train 1", role="train", start=0.0, end=10.0))

        self.assertEqual(set(controls), {"source_type", "source_path", "mapping_path", "manifest_path"})
        for name in ("source_type", "source_path", "mapping_path"):
            self.assertTrue(controls[name].status.is_different_from_default(), name)
        # A value that equals the default is not shown as changed, although the user's session set it.
        self.assertFalse(controls["manifest_path"].status.is_different_from_default())

        controls["source_path"].status.set_default()
        self.assertEqual(state.source_path, "/sample/telemetry.csv")
        self.assertEqual(controls["source_path"].value, "/sample/telemetry.csv")
        self.assertEqual(controls["source_path"].field.tooltip, "/sample/telemetry.csv")
        self.assertFalse(controls["source_path"].status.is_different_from_default())
        # The reset unloaded the recording, and the page is rebuilt without it.
        self.assertFalse(state.loaded)
        self.assertEqual(state.segments, [])
        self.assertEqual(self._rebuilds, [True])

        controls["mapping_path"].status.set_default()
        self.assertEqual(state.mapping_path, "")
        self.assertFalse(controls["mapping_path"].status.is_different_from_default())

        controls["source_type"].status.set_default()
        self.assertIs(state.source_type, TelemetrySource.CSV)
        self.assertFalse(controls["source_type"].status.is_different_from_default())

    async def test_without_session_defaults_the_source_resets_to_an_empty_csv_source(self) -> None:
        state = MotionDataState(source_type=TelemetrySource.LEROBOT, source_path="/data/dataset")
        page = await self._build(state)
        controls = page._source_controls

        self.assertTrue(controls["source_type"].status.is_different_from_default())
        self.assertTrue(controls["source_path"].status.is_different_from_default())
        for name in ("mapping_path", "manifest_path"):
            self.assertFalse(controls[name].status.is_different_from_default(), name)

        controls["source_path"].status.set_default()
        self.assertEqual(state.source_path, "")
        self.assertIs(state.status, MotionDataStatus.EMPTY)
