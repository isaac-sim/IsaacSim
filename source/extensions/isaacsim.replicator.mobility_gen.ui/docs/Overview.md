# Overview

This extension provides a user interface for creating teleoperated mobility data collection sessions in Isaac Sim. It enables users to configure robot types, scenario parameters, and occupancy maps to generate machine learning training datasets through physics-based simulation with real-time control input.

```{image} ../../../../source/extensions/isaacsim.replicator.mobility_gen.ui/data/docs_images/startup_preview.png
---
align: center
---
```


## Functionality

The extension supports multiple robot configurations and scenario types for mobility data generation. Users can select from available robot models and scenario configurations to create customized data collection sessions. The system handles automatic stage loading, robot spawning, camera setup, and physics simulation management.

Real-time teleoperation is supported through both keyboard and gamepad inputs, allowing users to control robots within the simulated environment. The extension automatically records timestamped datasets during teleoperation sessions, capturing robot poses, joint states, actions, and occupancy metadata for machine learning applications.

## UI Components

The extension provides a single window, shown when the extension is enabled and docked next to Property. Closing it and reopening it from *Tools > Robotics > MobilityGen* returns to the same window. It holds three tabs.

### Setup

The Setup tab provides configuration options for scenario setup. Users can select robot types through dropdown menus, choose scenario configurations, and specify USD stage files and occupancy maps for the simulation environment. Enabling **Use Current Stage** builds from the stage that is already open in Isaac Sim instead of a path typed into the field.

For the converted tutorial, select `DD100Robot` for ZED X left output or `DD100MultiSensorRobot` for the stereo rig from `data/robots/dd100.yaml`. Both use the actual nested DD100 chassis articulation. Sensor images are generated during replay, not UI recording.

The Build button loads the stage, spawns the robot, and starts the simulation, reporting each step as it runs.

### Occupancy Map

The Occupancy Map tab displays the occupancy map. Selecting a `map.yaml` file previews it immediately; once a scenario is built, the same view tracks the robot's position in real time. This provides visual feedback during teleoperation sessions, showing the robot's location within the mapped environment and helping users navigate effectively during data collection.

The occupancy map visualization updates dynamically as the robot moves through the environment, providing spatial context for the recorded mobility data. The tab also links out to the Occupancy Map Generation window for creating a map of the current stage.

### Record

The Record tab allows users to start and stop data collection sessions, with automatic timestamping and directory management. It displays the current recording name and duration, and the number of recordings collected so far. Recordings are written to `~/MobilityGenData/recordings` unless the output directory is changed on this tab.

## Integration

The extension integrates with the core MobilityGen framework through the `isaacsim.replicator.mobility_gen` dependency, which provides the underlying scenario management and data generation capabilities. It utilizes `isaacsim.gui.components` for consistent UI element construction across the interface.

Physics simulation integration occurs through Isaac Sim's physics callbacks, allowing the extension to advance scenarios and handle data recording in sync with the simulation timestep. The system manages stage caching and restoration to ensure consistent scenario replay conditions.

## Data Recording

Recording sessions generate timestamped datasets in structured directories, with automatic file management and metadata capture. The extension creates configuration files alongside recorded data, preserving scenario parameters, robot configurations, and occupancy map information for dataset reproducibility.

Data recording operates in real-time during teleoperation sessions, capturing robot states, input commands, and environmental data at each physics timestep. The recording system handles file I/O operations asynchronously to maintain simulation performance during data collection.
