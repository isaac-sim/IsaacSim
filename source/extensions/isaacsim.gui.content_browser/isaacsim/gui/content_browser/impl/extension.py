# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Extension module for Isaac Sim content browser implementation with enhanced file browsing capabilities."""

import asyncio
import weakref
from typing import Any

import carb
import omni.ext
import omni.kit.app
from carb import eventdispatcher
from omni.kit.window.content_browser import get_content_window
from omni.kit.window.file_importer import get_file_importer
from omni.kit.window.filepicker import UI_READY_GLOBAL_EVENT

from .detail_view import ExtendedFileInfo
from .isaac_collection import IsaacCollection


class Extension(omni.ext.IExt):
    """The Extension class."""

    # Defined on the class so on_shutdown is safe even if on_startup did not run to completion.
    _restore_collection_task: asyncio.Task | None = None
    _restore_requested: bool = False

    def on_startup(self, ext_id: str) -> None:
        """Method called when the extension is loaded/enabled.

        Args:
            ext_id: The extension identifier.
        """
        carb.log_info(f"on_startup {ext_id}")
        self._content_browser_ref = weakref.ref(get_content_window(), lambda ref: self.destroy())
        self._file_picker_collection = None
        self._file_picker_dialog_ref = None
        self._file_picker_ui_ready_sub = eventdispatcher.get_eventdispatcher().observe_event(
            observer_name="isaacsim.gui.content_browser.file_picker",
            event_name=UI_READY_GLOBAL_EVENT,
            on_event=self._on_file_picker_ui_ready,
        )
        self._add_isim_content()
        # omni.simready.content.browser rebuilds the whole Content Browser widget shortly after startup (to add its
        # search toolbar). The rebuild creates a new navigation model, which drops the collection registered above,
        # so the Isaac Sim folders disappear from the folder tree. The rebuild raises `UI_READY_GLOBAL_EVENT`, so
        # listen for it and put the collection back if it was lost.
        self._content_ui_ready_sub = eventdispatcher.get_eventdispatcher().observe_event(
            observer_name="isaacsim.gui.content_browser.content_ui_rebuilt",
            event_name=UI_READY_GLOBAL_EVENT,
            on_event=self._on_content_browser_ui_ready,
        )

    def _on_content_browser_ui_ready(self, _event: eventdispatcher.Event) -> None:
        """Re-register the Isaac Sim collection if a Content Browser UI rebuild dropped it.

        The event is also raised for other file picker windows and after rebuilds that keep the collection, so this
        only acts when the collection is missing from the Content Browser navigation model.

        Args:
            _event: The UI ready event. Its payload is not used.
        """

        async def restore_async() -> None:
            """Re-register the collection after each pending rebuild event, one at a time."""
            try:
                while self._restore_requested:
                    self._restore_requested = False
                    # Wait a frame so the rebuild has finished before the navigation model is inspected.
                    await omni.kit.app.get_app().next_update_async()
                    content_browser = self._content_browser_ref()
                    view = content_browser.api.view if content_browser else None
                    if not view or self._isaac_collection in view.navigation_model.collection_items:
                        continue
                    carb.log_info(
                        "Content Browser UI was rebuilt without the Isaac Sim collection, registering it again"
                    )
                    # Deregister first in case the API still holds the stale registration from before the rebuild.
                    content_browser.api.deregister_collection_item(self._isaac_collection)
                    content_browser.api.register_collection_item(self._isaac_collection)
                    # Registering only updates the model. The tree view was built without the collection, so refresh
                    # it (one frame later) to draw the folder, then restore the expanded state of the collection.
                    await omni.kit.app.get_app().next_update_async()
                    view.filebrowser.refresh_ui()
                    self._expand_collections()
            except Exception as e:  # noqa: BLE001
                # The Content Browser UI is private to Kit and may change or be closed mid-way. This is a best-effort
                # workaround, so log and carry on instead of leaving an unretrieved task exception.
                carb.log_warn(f"Could not restore the Isaac Sim collection after a Content Browser rebuild: {e}")

        # Never cancel a restore that is already running: it could be between registering the collection and
        # refreshing the tree. Ask it to check again once it is done instead.
        self._restore_requested = True
        if self._restore_collection_task and not self._restore_collection_task.done():
            return
        self._restore_collection_task = asyncio.ensure_future(restore_async())

    def _on_file_picker_ui_ready(self, _event: eventdispatcher.Event) -> None:
        """Add the Isaac Sim collection to a newly created File Importer dialog."""
        file_importer = get_file_importer()
        dialog = file_importer.get_dialog() if file_importer else None
        if not dialog:
            return

        if self._file_picker_dialog_ref and self._file_picker_dialog_ref() is dialog:
            return

        self._deregister_file_picker_collection()

        file_picker_api = self._get_file_picker_api(dialog)
        if not file_picker_api:
            return

        collection = IsaacCollection()
        if file_picker_api.register_collection_item(collection):
            self._file_picker_collection = collection
            self._file_picker_dialog_ref = weakref.ref(dialog)

    @staticmethod
    def _get_file_picker_api(dialog: Any) -> Any | None:
        """Get the API owned by a File Picker dialog.

        Args:
            dialog: File Picker dialog to inspect.

        Returns:
            File Picker API when available, otherwise None.
        """
        # `FilePickerDialog` does not expose its `FilePickerAPI` publicly yet.
        widget = getattr(dialog, "_widget", None)
        return getattr(widget, "api", None) if widget else None

    def _deregister_file_picker_collection(self) -> None:
        """Remove the Isaac Sim collection from the previously tracked File Picker dialog."""
        dialog = self._file_picker_dialog_ref() if self._file_picker_dialog_ref else None
        file_picker_api = self._get_file_picker_api(dialog) if dialog else None
        if file_picker_api and self._file_picker_collection:
            file_picker_api.deregister_collection_item(self._file_picker_collection)

        self._file_picker_collection = None
        self._file_picker_dialog_ref = None

    def _add_isim_content(self) -> None:
        """Adds Isaac Sim content to the content browser.

        Registers the Isaac collection, expands collections, and populates asset information.
        """
        content_browser = self._content_browser_ref()
        if not content_browser:
            return

        self._isaac_collection = IsaacCollection()
        content_browser.api.register_collection_item(self._isaac_collection)
        self._expand_collections()
        self._populate_asset_info()

    def _populate_asset_info(self) -> None:
        """Populates asset information in the content browser.

        Adds an extended file info detail frame to display additional asset information.
        """
        content_browser = self._content_browser_ref()
        if not content_browser:
            return

        assetFileInfo = ExtendedFileInfo()
        content_browser.api.add_detail_frame_from_controller("File Info", assetFileInfo)

    def _expand_collections(self) -> None:
        """Expands the Isaac Sim collection in the content browser.

        Asynchronously expands the Isaac collection while collapsing other collections after the UI is ready.
        """
        # Only expand Isaac Sim collection after the UI is ready

        async def expand_collections_async() -> None:
            # The collection expand status is set 6 frames later after the window displayed
            for _ in range(7):
                await omni.kit.app.get_app().next_update_async()

            content_browser = self._content_browser_ref()
            if not content_browser:
                return

            view = content_browser.api.view
            if view:
                for collection in view.navigation_model.collection_items:
                    view.filebrowser.set_expanded(
                        collection, expanded=collection == self._isaac_collection, recursive=False
                    )

        asyncio.ensure_future(expand_collections_async())

    def on_shutdown(self) -> None:
        """Method called when the extension is disabled."""
        carb.log_info(f"on_shutdown")

        self._deregister_file_picker_collection()
        self._file_picker_ui_ready_sub = None
        self._content_ui_ready_sub = None
        # Stop a pending restore so it cannot re-register the collection after it is removed below.
        if self._restore_collection_task:
            self._restore_collection_task.cancel()
            self._restore_collection_task = None
        content_browser = self._content_browser_ref()
        if content_browser:
            content_browser.api.delete_detail_frame("File Info")
            content_browser.api.deregister_collection_item(self._isaac_collection)
