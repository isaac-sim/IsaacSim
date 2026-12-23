# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim-protocol-ovsim` provides the OV Sim World State Data Plane API 0.4.9 protocol files, generated
  messages, value conversions and status helpers. It depends on Protobuf, not on gRPC. It replaces the protocol of
  the removed `isaacsim-ovsim` package: include `isaacsim/protocol/ovsim/Protocol.hpp` in place of
  `isaacsim/ovsim/protos/grpc/Protocol.hpp`. The `worldstate.proto` and `simulation.proto` files move under
  `protos/nvidia/omniverse/simulation/`.
- C++ clients, servers and transports share the backend-independent `Call.hpp`, `IWorldStateConnection.hpp` and
  `IWorldStateListener.hpp` interfaces. Python exposes `IWorldStateConnection` and `IWorldStateListener` as opaque
  handles that a transport creates.
