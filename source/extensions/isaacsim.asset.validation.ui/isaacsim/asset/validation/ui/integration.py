# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""UI-owned saved-asset validation integration."""

from __future__ import annotations

import asyncio
from collections.abc import Callable

from isaacsim.asset.validation.ui.saved_validation import SavedValidationOutcome, _failure_report, run_saved_validation

_provider: Callable[..., asyncio.Task[SavedValidationOutcome]] | None = None


def start_saved_asset_validation(
    asset_uri: str, profile_id: str, version: str, *, show_results: bool = True, report_uri: str = ""
) -> asyncio.Task[SavedValidationOutcome]:
    """Start isolated persisted-asset validation using the enabled validator extension.

    The visual path reserves its window before returning and refuses a busy window.
    The report-only path never creates, shows, focuses, or changes a validator window.

    Args:
        asset_uri: Persisted USD asset URI to read in an isolated worker.
        profile_id: Exact SimReady profile ID to validate against.
        version: Exact version of the requested profile.
        show_results: Whether to reserve and publish to the lifecycle-owned results window.
        report_uri: Intended JSON report destination. An empty value skips report persistence;
            use ``default_report_uri(asset_uri)`` to request an adjacent sidecar.

    Returns:
        Task to await for the report and separate validation and persistence errors.
        Cancelling the task stops its worker and propagates cancellation to the awaiter.

    Raises:
        RuntimeError: If the extension is unavailable, its service is shutting down, the visual
            results window is busy, or the requested visual profile cannot be resolved.
        ValueError: If a visual selection is excluded by the profile catalog.

    Example:

        .. code-block:: python

            async def after_reviewed_save():
                try:
                    task = start_saved_asset_validation(
                        "./assets/robot.usda", "Robot-Body", "3.1.0",
                        show_results=False, report_uri="./assets/robot.usda.simready-validation.json",
                    )
                except RuntimeError as error:
                    print(error)
                    return
                outcome = await task
                if outcome.error or outcome.report_error:
                    print(outcome.error or outcome.report_error)
    """
    if _provider is None:
        raise RuntimeError("Enable isaacsim.asset.validation.ui to validate saved assets.")
    return _provider(asset_uri, profile_id, version, show_results=show_results, report_uri=report_uri)


class SavedValidationService:
    """Own background workers and optionally publish results to the extension's window.

    Args:
        get_window: Factory returning the owned results window. Called only for visual requests;
            it may raise to refuse a busy window.

    Example:

        .. code-block:: python

            service = SavedValidationService(get_results_window)
    """

    def __init__(self, get_window: Callable) -> None:
        self._closed = False
        self._get_window = get_window
        self._tasks: set[asyncio.Task] = set()

    def start(
        self, asset_uri: str, profile_id: str, version: str, *, show_results: bool = True, report_uri: str = ""
    ) -> asyncio.Task[SavedValidationOutcome]:
        """Reserve optional results UI and start one independently owned worker.

        Args:
            asset_uri: Persisted USD asset URI read by the worker.
            profile_id: Exact SimReady profile ID to validate against.
            version: Exact profile version to resolve.
            show_results: Whether to reserve the results window before returning the task.
                A report-only request never calls the window factory.
            report_uri: JSON report destination. An empty value skips report persistence.

        Returns:
            Task yielding the report, validation error, and independent report-write error.
            Task cancellation stops its worker and propagates to its awaiter.

        Raises:
            RuntimeError: If the service is closed, the visual window is busy, or the
                requested visual profile cannot be resolved.
            ValueError: If the visual profile is excluded by its catalog.

        Example:

            .. code-block:: python

                task = service.start(
                    "./assets/robot.usda", "Robot-Body", "3.1.0", show_results=False,
                )
                outcome = await task
                print(outcome.error or outcome.report_error or "Validation completed")
        """
        if self._closed:
            raise RuntimeError("Saved validation service is shutting down")
        window = self._get_window() if show_results else None
        if window is not None:
            window.reserve_saved_validation(asset_uri, profile_id, version)

        started = False

        async def run() -> SavedValidationOutcome:
            nonlocal started
            started = True
            outcome = None
            try:
                outcome = await run_saved_validation(asset_uri, profile_id, version, report_uri)
                return outcome
            except asyncio.CancelledError:
                error = "Saved-asset validation cancelled."
                outcome = SavedValidationOutcome(_failure_report(asset_uri, profile_id, version, error), error=error)
                raise
            except Exception as exc:
                error = str(exc) or type(exc).__name__
                outcome = SavedValidationOutcome(
                    _failure_report(asset_uri, profile_id, version, error),
                    error=error,
                    report_uri=report_uri,
                    report_error=f"Validation report was not written to {report_uri}" if report_uri else "",
                )
                return outcome
            finally:
                if window is not None and outcome is not None and not self._closed:
                    window.complete_saved_validation(outcome.report, outcome.error)

        task = asyncio.ensure_future(run())
        self._tasks.add(task)

        def on_done(completed: asyncio.Task) -> None:
            self._tasks.discard(completed)
            if window is not None and not started and completed.cancelled() and not self._closed:
                error = "Saved-asset validation cancelled."
                window.complete_saved_validation(_failure_report(asset_uri, profile_id, version, error), error)

        task.add_done_callback(on_done)
        if window is not None:
            window.attach_saved_validation_task(task)
        return task

    def destroy(self) -> None:
        """Cancel every worker before releasing the lifecycle provider.

        Pending tasks receive cancellation; later calls to ``start`` raise ``RuntimeError``.

        Example:

            .. code-block:: python

                service.destroy()
        """
        self._closed = True
        for task in tuple(self._tasks):
            task.cancel()
        self._tasks.clear()
        self._get_window = None
