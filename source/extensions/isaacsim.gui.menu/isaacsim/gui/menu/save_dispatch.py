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

"""Lifecycle-owned interception of Kit Save, including stage-transition prompts."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable

__all__ = ["register_save_handler"]

_save_handler: Callable[[], bool] | None = None
_dispatching = False
_registration: object | None = None
_restore_file_save: Callable[[], None] | None = None
_after_save_tasks: set[asyncio.Task] = set()


def register_save_handler(
    callback: Callable[[], bool],
    *,
    file_save_handler: Callable[[Callable[..., None], bool], bool] | None = None,
) -> Callable[[], None]:
    """Register the sole interactive Save handler and return its release callback.

    Args:
        callback: Synchronous handler returning True when it owns the Save request
            (including an already-open review), or False for native Save. It must
            schedule asynchronous work itself and never invoke this action again.
        file_save_handler: Optional shared Kit Save handler. Receives a native
            Save continuation and whether a caller awaits completion. Invoke the
            continuation with reviewed=True after review succeeds, or without
            arguments for native fallback. The continuation also accepts an optional
            ``after_save`` async callback receiving the success flag and message.
            It runs after native completion and before the original completion callback;
            the hook chooses whether to perform post-success work. Hook failures
            do not undo a successful save.

    Returns:
        Idempotent release callback to invoke on adapter shutdown.

    Raises:
        RuntimeError: If another adapter already owns interactive Save.
        TypeError: If callback is not callable.
    """
    global _save_handler, _registration, _restore_file_save
    if not callable(callback):
        raise TypeError("Save handler must be callable")
    if _save_handler is not None:
        raise RuntimeError("Interactive Save already has a registered handler")
    _save_handler = callback
    token = object()
    _registration = token
    try:
        shared_handler = file_save_handler or (lambda _native, _awaiting: callback())
        _restore_file_save = _intercept_file_save(shared_handler, token)
    except Exception:
        clear_save_handler()
        raise

    def release() -> None:
        global _save_handler, _registration
        if _registration is token:
            clear_save_handler()

    return release


def _intercept_file_save(handler: Callable, token: object) -> Callable[[], None]:
    """Wrap Kit's common Save entry point until this registration is released."""
    import omni.usd
    from omni.kit.window.file.file_window import DialogOptions, FileUtils

    original = FileUtils.save

    def save(
        instance: object,
        callback: Callable | None,
        allow_skip_sublayers: bool = False,
        *args: object,
        **kwargs: object,
    ) -> None:
        options = args[0] if args else kwargs.get("dialog_options", DialogOptions.NONE)
        if _registration is not token or options == DialogOptions.FORCE:
            # Save With Options remains the explicit native alternative.
            original(instance, callback, allow_skip_sublayers, *args, **kwargs)
            return
        stage = omni.usd.get_context().get_stage()

        def completed(result: bool, message: str) -> None:
            # Kit's transition callbacks accept *args but do not check result.
            if _registration is token and stage is omni.usd.get_context().get_stage():
                if callback is not None and (result or not allow_skip_sublayers):
                    callback(result, message)

        def native_save(
            *,
            reviewed: bool = False,
            after_save: Callable[[bool, str], Awaitable[None]] | None = None,
        ) -> None:
            if _registration is not token or stage is not omni.usd.get_context().get_stage():
                return
            claimed = False

            def after_native_save(result: bool, message: str) -> None:
                nonlocal claimed
                if _registration is not token or stage is not omni.usd.get_context().get_stage():
                    return
                if claimed:
                    return
                claimed = True

                async def finish() -> None:
                    try:
                        await asyncio.wait_for(after_save(result, message), timeout=300)
                    except asyncio.CancelledError:
                        return
                    except Exception as exc:
                        import carb

                        carb.log_warn(f"Post-save operation failed after successful persistence: {exc}")
                    completed(result, message)

                task = asyncio.ensure_future(finish())
                _after_save_tasks.add(task)
                task.add_done_callback(_after_save_tasks.discard)

            on_done = after_native_save if after_save is not None else completed if callback is not None else None
            if reviewed and stage is not None and not stage.GetRootLayer().anonymous:
                # Complete final native writes before post-save work or the original transition.
                instance.save_layers("", omni.usd.get_dirty_layers(stage, True), on_done)
            else:
                original(instance, on_done, allow_skip_sublayers, *args, **kwargs)

        consumed = handler(native_save, callback is not None)
        if not isinstance(consumed, bool):
            raise TypeError("Save handler must return a boolean")
        if not consumed:
            native_save()

    FileUtils.save = save

    def restore() -> None:
        if FileUtils.save is save:
            FileUtils.save = original

    return restore


def dispatch_save(native_save: Callable[[], None]) -> None:
    """Invoke the adapter once, delegating unconsumed requests to native Save.

    Args:
        native_save: Native File Save callback.

    Raises:
        TypeError: If the registered handler does not return a boolean.

    Handler failures propagate to the UI caller; they must not trigger an
    indiscriminate native save. Recursive dispatch is consumed without writing.
    """
    global _dispatching
    if _dispatching:
        return
    _dispatching = True
    try:
        consumed = _save_handler() if _save_handler is not None else False
        if not isinstance(consumed, bool):
            raise TypeError("Save handler must return a boolean")
        if not consumed:
            native_save()
    finally:
        _dispatching = False


def clear_save_handler() -> None:
    """Release adapter references when the menu extension shuts down."""
    global _save_handler, _registration, _restore_file_save
    if _restore_file_save is not None:
        _restore_file_save()
        _restore_file_save = None
    _save_handler = None
    _registration = None
    for task in tuple(_after_save_tasks):
        task.cancel()
    _after_save_tasks.clear()
