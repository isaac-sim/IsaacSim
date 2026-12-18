# Overview

The isaacsim.ros2.urdf extension extends the URDF Importer to fetch and import robot descriptions directly from ROS 2 nodes. It queries ROS 2 nodes for the `robot_description` parameter and resolves `package://` URLs to filesystem paths, enabling import workflows for robots configured in a ROS 2 environment. The extension registers a **File → Import from ROS2 URDF Node** menu entry that opens a dedicated import window.

Start Isaac Sim from a terminal in which the robot workspace has been sourced. The workspace must provide the node that publishes `robot_description` and the robot description or mesh packages referenced by `package://` URLs. The bundled ROS 2 libraries configured by the launchers provide the bridge runtime, but they do not include robot-specific description or mesh packages.

```{image} ../../../../source/extensions/isaacsim.ros2.urdf/data/preview.png
---
align: center
---
```


## Functionality

### Robot Description Retrieval

The extension queries ROS 2 nodes to retrieve robot descriptions through the `robot_description` parameter. **{class}`RobotDefinitionReader <isaacsim.ros2.urdf.RobotDefinitionReader>`** handles this process as a singleton that maintains a transient ROS 2 node for querying. When a target node name is provided, it calls the `GetParameters` service on that node in a background thread, fetches the URDF content, and automatically resolves any `package://` URLs to absolute filesystem paths.

```python
reader = RobotDefinitionReader()
reader.start_get_robot_description("robot_state_publisher")
```

### Package URL Resolution

ROS 2 URDF files commonly reference resources using `package://` URLs. The extension provides utilities to resolve these URLs to absolute filesystem paths by locating the package's share directory. **{func}`package_path_to_system_path <isaacsim.ros2.urdf.package_path_to_system_path>`** converts a package name and optional relative path into an absolute system path, while **{func}`replace_package_urls_with_paths <isaacsim.ros2.urdf.replace_package_urls_with_paths>`** processes entire URDF strings to replace all package URLs with their resolved paths.

```python
# Resolve a single package path
mesh_path = package_path_to_system_path("my_robot_description", "meshes/base_link.dae")

# Replace all package URLs in a URDF string
updated_urdf, package_found = replace_package_urls_with_paths(urdf_string)
```

### Import Window

**{class}`RobotDescription <isaacsim.ros2.urdf.RobotDescription>`** manages the import window opened from the File menu. It orchestrates the full workflow: building the option widget, querying the ROS 2 node for the URDF, writing a temporary URDF file, running the standard URDF import pipeline, and opening or referencing the resulting USD stage. The retrieved URDF is written to a system temp directory and deleted after import. When no explicit USD output folder is set in the UI, the URDF importer writes the USD alongside the temporary URDF; set the **USD Output** folder in the Model section to control where the final USD is saved. Status feedback is displayed in the UI — green when a node is found successfully, red when the node or parameter is unavailable.

### Import UI Widget

**{class}`Ros2UrdfOptionWidget <isaacsim.ros2.urdf.Ros2UrdfOptionWidget>`** provides the UI controls within the import window, organized into collapsible sections:

- **Model** — ROS 2 node name field, a Find Node button to trigger the parameter fetch, a status label with color-coded feedback, and a USD output folder picker.
- **Colliders** — Collision from visuals toggle, a collision type dropdown (Convex Hull, Convex Decomposition, Bounding Sphere, Bounding Cube) that appears when collision from visuals is enabled, and an allow self-collision toggle.
- **Options** — The standard URDF importer controls for robot and base type, stage references, mesh merging and decimation, and debug mode.
- **Import** — Button to execute the import with the current settings.

### Command Integration

**{class}`URDFImportFromROS2Node <isaacsim.ros2.urdf.URDFImportFromROS2Node>`** encapsulates the import operation as a Kit command, allowing the robot description import to be triggered programmatically or through UI interactions.

```{deprecated} 2.3.0
The ``URDFImportFromROS2Node`` Kit command is deprecated. Use ``RobotDefinitionReader`` and ``URDFImporter`` directly instead.
```

## Integration

This extension builds upon isaacsim.asset.importer.urdf.ui by adding ROS 2-specific import capabilities. It uses isaacsim.ros2.bridge for the ROS 2 runtime environment and communicates with ROS 2 nodes via `rclpy` and the standard `GetParameters` service. The workflow integrates with the existing URDF import pipeline — once the robot description is retrieved and `package://` URLs are resolved, the standard URDF importer handles USD asset creation.
