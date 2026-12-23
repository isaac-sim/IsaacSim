# Changelog

## [Unreleased]

### Added

- `ViewportManager.has_subscription()` and C++ `hasSubscription()` check a pane's owner and source
  without renewing its inactivity lease.

## [7.0.0a2] - 2026-12-21

### Added

- `ViewportManager` manages subscriptions and retained frames. When several visible panes share a source, it
  requests the size of the pane with the largest area.
- Viewport owners can pick a point or region and optionally check that the capture is still current.
