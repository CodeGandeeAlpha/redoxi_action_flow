# Shared YOLO nodes

The model packages register ROS components and standalone executables. The shared node template owns lifecycle transitions, delivery ports, inference resources and conversion to the existing detection messages. Each concurrent request leases a separate input/output buffer. Both pose delivery modes attach the COCO skeleton through the same pose template.

The model layer in `redoxi_dnn_models` loads the backend, prepares images and restores coordinates. Families validate their own tensors and select candidates before restoration. YOLOv8 uses distribution decoding for raw boxes and configurable overlap suppression. YOLO26 consumes normalized single-person-class rows or direct-distance raw heads and skips overlap suppression. The generic inference plugins operate only on tensor ports.

Build the family package with its dependencies using `colcon build --packages-up-to yolo8_series yolo26_series`. After sourcing the installed workspace, inspect `ros2 component types`, `ros2 pkg executables yolo8_series` and `ros2 pkg executables yolo26_series`. The common package itself contributes no runtime node.
