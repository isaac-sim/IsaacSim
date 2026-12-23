# Changelog

All notable changes to the `isaacsim.sensors.physics.providers` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- One physics provider can run multiple sensor models against a simulation context. Each sensor must match
  exactly one model by its applied schemas.
- If the provider cannot read a body, only the affected sensor fails. If a whole step fails after computation
  begins, the provider requires a reset.
