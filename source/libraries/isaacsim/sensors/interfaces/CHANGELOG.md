# Changelog

All notable changes to the `isaacsim.sensors.interfaces` module are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Use `SensorModel` to associate a sensor type with an applied schema. Each named tensor in a sample defines a
  separate output.
- Pass a provider to a sensor participant with `SensorProviderHandle` in C++ or `SensorProvider` in Python.
  Providers can use the participant’s context and declare whether they need physics body transforms or write
  to the stage.
