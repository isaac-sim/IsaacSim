# Isaac Sim Viewer controls

This page lists the keyboard and mouse bindings of the Isaac Sim Viewer and its shared application
client. LMB, MMB, and RMB mean the left, middle, and right mouse buttons. On macOS, Alt is Option.
For selection, you can use Cmd or Ctrl.

## Viewport camera

These bindings use Kit's camera manipulator defaults. Camera gestures do not depend on picking
support.

| Input | Action |
| --- | --- |
| Alt + LMB drag | Orbit around the camera target. |
| MMB drag, with any modifiers | Pan. |
| Alt + RMB drag | Dolly toward or away from the target. |
| Mouse wheel | Dolly. |
| RMB drag | Look around in place. Hold RMB to enter flight mode. |
| RMB + W / S | Fly forward / backward. |
| RMB + A / D | Fly left / right. |
| RMB + Space / C | Fly up / down. |
| RMB + Q / E | Fly up / down, as aliases for Space / C. |
| Shift while pressing a flight key | Fly at twice the normal speed. |
| F | Frame the selection in the focused viewport. |

To stop flight, release RMB. If the window loses focus, flight stops and the client clears held
keys. Alt + RMB is dolly, so it does not enter flight mode. Shift/Ctrl/Cmd + LMB are selection
gestures, including on a trackpad. To move the camera, use the bindings above. A camera gesture
never selects a prim on release.

## Viewport selection and transforms

| Input | Action |
| --- | --- |
| LMB click | Replace the selection with the picked prim. Empty space clears the selection. |
| LMB drag away from a gizmo handle | Replace selection with the prims inside the rectangle. |
| Shift + LMB click or rectangle | Add picked prims to the selection. |
| Ctrl/Cmd + LMB click or rectangle | Remove picked prims from the selection. |
| Shift + Ctrl/Cmd + LMB click or rectangle | Add. Shift has priority, as in Kit. |
| Escape during a rectangle | Cancel without changing the selection. |
| Q | Select the Selection tool. This hides transform handles. |
| W / E / R | Select Translate / Rotate / Scale. |
| Repeat W or E, or click the active Translate/Rotate button | Switch that tool between Local and World space. |
| RMB, hold, or Right/Down Arrow on a Translate/Rotate toolbar button | Open its Local/World menu. |
| LMB drag on a gizmo handle | Transform the selection with that handle. |
| Shift during a gizmo drag | Fine adjustment. |
| Escape during a gizmo drag | Cancel the transform. |

OVRTX and Vulkan support rectangle selection. OpenGL supports point picks only, so a left drag in
an OpenGL viewport keeps the selection unchanged. Selection gestures work with every tool.

If rectangle results are too large or truncated, the client keeps the selection unchanged and shows
an explanation.

Camera gestures take priority over gizmo handles. Otherwise, a handle owns its drag and the viewport
image owns selection. The button/modifier choice at pointer-down determines the camera or selection
gesture until release. A tool change or a scene reload cancels an active rectangle. Scale (R) is
available only while the simulation is stopped.

Q/W/E/R tool shortcuts apply when the viewport or its toolbar/tab has keyboard focus. During camera
navigation, flight keys have priority over tool shortcuts. Text input in a text field does not
activate viewport shortcuts.

## Other panels

The Stage browser uses list selection conventions. Its Ctrl/Cmd behavior differs from viewport
selection.

| Context and input | Action |
| --- | --- |
| Stage: LMB on a row | Select that prim. |
| Stage: Shift + LMB on a row | Select the inclusive range from the anchor in expanded/filtered row order. |
| Stage: Ctrl/Cmd + LMB on a row | Toggle that prim. |
| Stage: Ctrl/Cmd + Shift + LMB on a row | Add the range to the selection. |
| Stage: click the visibility icon | Toggle visibility. During Play/Pause, this lasts until Stop. |
| Inspector: drag an editable numeric value | Scrub the value. You must type mixed numeric values. |
| Inspector: Shift during scrubbing | Coarse adjustment (10×). |
| Inspector: Ctrl or Alt during scrubbing | Fine adjustment (0.1×). Integers keep a minimum step of one. |
| Inspector: double-click an editable value | Type a value. |
| Inspector input: Enter or focus loss / Escape | Commit / cancel the edit. |
| Content: double-click a directory / scene | Enter the directory / open the scene. |
| Content: RMB on an item | Open its context menu. |
| Content path input: Enter / Escape | Navigate / leave the path editor. |
| Content rename input: Enter / Escape | Commit / cancel the rename. |
| Dock tab: LMB, Enter, or Space | Activate the tab. |
| Dock tab: drag | Reorder or dock the panel. |
| Open context menu: Up/Down Arrow | Move focus between enabled items. |
| Open menu: Right Arrow on a submenu item | Open the submenu and focus its first enabled item. |
| Open submenu: Left Arrow | Return to its parent menu item. |
| Open menu: Enter or Space / Escape | Activate the focused item / dismiss the menu. |
| Menu bar: Left/Right Arrow, Home, End | Move between menus. |

The control under the pointer determines modifier meanings. Shift is fine adjustment on a gizmo and
coarse adjustment in a numeric inspector cell.

## Desktop shell

The Electron desktop shell registers these accelerators. The browser client uses menu actions and
the browser's own shortcuts instead.

| Input | Action |
| --- | --- |
| Ctrl/Cmd + O | Open Scene: show the content browser. |
| Ctrl/Cmd + Q | Quit. |
| Ctrl/Cmd + R | Reload the client. |
| Ctrl/Cmd + Shift + M | Toggle the menu bar. |
| F10 | Reveal/focus the menu bar. |
| Ctrl/Cmd + Plus / Minus / 0 | Increase / decrease / reset UI zoom. |
| F11, or Ctrl + Cmd + F on macOS | Toggle fullscreen. |
| Ctrl + Shift + I, or Cmd + Alt + I on macOS | Toggle developer tools. |

Alt without another key is reserved for viewport camera gestures, not menu activation.
