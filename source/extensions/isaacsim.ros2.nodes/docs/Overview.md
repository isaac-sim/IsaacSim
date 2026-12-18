# Overview

The `isaacsim.ros2.nodes` extension provides OmniGraph nodes that enable ROS 2 communication within Isaac Sim. This extension bridges robotics simulation with ROS 2 systems by offering nodes for publishing, subscribing, and handling services that can be connected in Action Graphs. It relies on `isaacsim.ros2.core` for the underlying ROS 2 functionality and integrates sensor data from camera and physics sensors into the ROS 2 ecosystem.

## Functionality

The extension registers OmniGraph nodes that handle ROS 2 message passing, services, and ros2_control setup. These nodes can be placed in Action Graphs to stream sensor data, receive commands, interact with ROS 2 topics and services, and configure an in-process ros2_control ControllerManager. The nodes inherit ROS distribution and core settings from `isaacsim.ros2.core`, which centralizes all ROS 2 Bridge configuration under `/exts/isaacsim.ros2.bridge/*`. This allows the nodes to automatically align with the configured ROS 2 environment at runtime without requiring separate configuration.

TF publishers aggregate compatible transform submissions by default so ROS 2 consumers receive one coherent transform snapshot per simulation tick. Publisher nodes that share the same ROS domain, topic, static or dynamic mode, and Quality of Service (QoS) profile contribute to one merged `tf2_msgs/msg/TFMessage` after OmniGraph evaluation instead of publishing one message per node. This avoids partial TF trees from multi-node graphs and reduces ROS 2 publisher and message overhead. Disable this behavior for debugging with `/exts/isaacsim.ros2.nodes/tfAggregation/enabled=false`.

## Integration

The extension depends on `isaacsim.ros2.core` for the ROS 2 backend, `isaacsim.ros2.control` for ControllerManager integration, `isaacsim.sensors.experimental.physics` for sensor data access, `isaacsim.sensors.physics.nodes` for physics sensor OmniGraph nodes, and `omni.graph` for the OmniGraph framework. It uses `isaacsim.core.experimental.utils` for stage and prim utilities, `isaacsim.core.experimental.objects` and `isaacsim.core.experimental.prims` for scene object creation in tests, and `isaacsim.core.rendering_manager` and `isaacsim.core.simulation_manager` for viewport and physics management. C++ publisher implementations for images and point clouds provide optimized data transfer for high-bandwidth sensor streams.

## Image encodings

In **Tools > Robotics > ROS 2 OmniGraphs > Camera**, enable **Color image** and select a **Pixel format** and **Compression**.

- With **None**, RGB8, NV12, NV21, and NV24 publish `sensor_msgs/msg/Image` on `/rgb`, `/nv12`, `/nv21`, and `/nv24`, respectively. For the NV formats, the camera helper converts the render product to limited-range BT.601 and preserves its dimensions.
- With **RGB8**, select **H.264** or **HEVC** to publish a `sensor_msgs/msg/CompressedImage` bitstream on `/rgb/compressed`. Both use the render product's `LdrColor` compression pipeline. For a manually authored graph, set the Camera Helper's `type` to `rgb_h264` or `rgb_hevc`. The ROS 2 decoder publishes RGB8 by default.

To publish an existing tightly packed buffer, select its encoding in **ROS2 Publish Image**. The dropdown offers `rgb8` (default), `rgba8`, `32FC1`, `32SC1`, `nv12`, `nv21`, and `nv24`.

All three NV encodings start with a full-resolution Y plane and use `step = width`. NV12 and NV21 use one chroma pair per 2×2 block, in UV and VU order respectively. Both require even dimensions and use `width * height * 3 / 2` bytes. NV24 stores one UV pair per pixel, accepts odd dimensions, and uses `width * height * 3` bytes.

## Lyrical GPU sensor payloads

With the Lyrical core backend, `rmw_fastrtps_cpp`, and the CUDA buffer plugin available, GPU Image and PointCloud2 publishers default to native buffers when their QoS uses volatile durability. Image data is copied device-to-device into transport-owned memory. Point clouds with auxiliary fields are packed directly into that memory. Each frame owns a fresh message and buffer through publication; CUDA access handles track completion and buffer reuse.

CPU input, older ROS distributions, non-volatile durability, and unavailable native allocation use the existing CPU path. Topic names and message definitions remain unchanged. ROS negotiates native delivery with eligible subscribers and serializes for CPU subscribers, which can still require a device-to-host copy. The native sensor path itself avoids forced host payload staging. See the core extension overview for Lyrical runtime selection.
