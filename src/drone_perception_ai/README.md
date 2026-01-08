# drone_perception_ai

> AI-enhanced perception for drone obstacle detection and tracking using YOLOv8

## Overview

This package provides real-time AI-powered perception capabilities:
- **YOLO Detection** - GPU-accelerated object detection using YOLOv8
- **Depth Fusion** - 3D positioning by combining RGB detections with depth data
- **Obstacle Tracking** - Multi-object tracking with velocity estimation

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                     AI PERCEPTION PIPELINE                       │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   /camera/color/image_raw                                       │
│            │                                                     │
│            ▼                                                     │
│   ┌─────────────────┐                                           │
│   │  YOLO Detector  │───► /yolo/detections (2D boxes)          │
│   │  (YOLOv8 + GPU) │───► /yolo/detection_image (visualization)│
│   └────────┬────────┘                                           │
│            │                                                     │
│            ▼                                                     │
│   ┌─────────────────┐    /camera/depth/image_raw               │
│   │  Depth Fusion   │◄────────────────────────────             │
│   │  (3D Position)  │───► /obstacles/positions                  │
│   └────────┬────────┘───► /obstacle_danger                      │
│            │                                                     │
│            ▼                                                     │
│   ┌─────────────────┐                                           │
│   │Obstacle Tracker │───► /threat_level                        │
│   │(Motion Predict) │───► /tracked_obstacles                    │
│   └─────────────────┘                                           │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

## Contents

```
drone_perception_ai/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── perception.yaml        # Configuration parameters
├── drone_perception_ai/
│   └── __init__.py
├── models/                    # YOLO model storage (optional)
└── scripts/
    ├── yolo_detector_node.py      # YOLOv8 detection
    ├── depth_fusion_node.py       # 3D positioning
    └── obstacle_tracker_node.py   # Multi-object tracking
```

---

## Nodes

### yolo_detector_node

Real-time object detection using YOLOv8.

**Features:**
- GPU acceleration (CUDA/TensorRT)
- Configurable confidence threshold
- Indoor obstacle class filtering
- Real-time visualization output

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RGB input |

**Publications:**

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/yolo/detections` | `Float32MultiArray` | 30 Hz | Raw detection data |
| `/yolo/detection_image` | `sensor_msgs/Image` | 30 Hz | Annotated visualization |
| `/yolo/markers` | `MarkerArray` | 30 Hz | RViz 2D markers |

**Detection Data Format:**
The `/yolo/detections` message contains flattened arrays:
```
[class_id, confidence, x1, y1, x2, y2, center_x, center_y, ...]
```

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `model_path` | string | `yolov8n.pt` | YOLO model file |
| `device` | string | `cuda` | Inference device (`cuda`/`cpu`) |
| `confidence_threshold` | float | 0.5 | Min detection confidence |
| `publish_rate` | float | 30.0 | Output rate (Hz) |
| `visualize` | bool | true | Enable visualization output |
| `image_topic` | string | `/camera/color/image_raw` | Input topic |

**Supported Classes (Indoor Obstacles):**
| COCO ID | Class |
|---------|-------|
| 0 | Person |
| 56 | Chair |
| 57 | Couch |
| 58 | Plant |
| 59 | Bed |
| 60 | Dining Table |
| 62 | TV |
| 63 | Laptop |

---

### depth_fusion_node

Combines 2D YOLO detections with depth data for 3D positioning.

**Algorithm:**
1. Receive 2D bounding boxes from YOLO
2. Extract depth values at detection center (median filtered)
3. Convert pixel coordinates to 3D using camera intrinsics
4. Classify distance as danger/warning/safe

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth image |
| `/yolo/detections` | `Float32MultiArray` | 2D detections |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/obstacles/positions` | `geometry_msgs/PoseArray` | 3D positions |
| `/obstacles/markers` | `MarkerArray` | RViz 3D visualization |
| `/obstacle_danger` | `std_msgs/Bool` | Danger zone alert |
| `/closest_ai_obstacle` | `std_msgs/Float32` | Nearest distance |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `depth_topic` | string | `/camera/depth/image_raw` | Depth input |
| `min_depth` | float | 0.2 | Min valid depth (m) |
| `max_depth` | float | 10.0 | Max valid depth (m) |
| `danger_distance` | float | 1.0 | Red zone threshold (m) |
| `warning_distance` | float | 2.0 | Yellow zone threshold (m) |

**Distance Zones:**
```
┌──────────────────────────────────────────────────────────┐
│               OBSTACLE DISTANCE ZONES                     │
├──────────────────────────────────────────────────────────┤
│                                                           │
│  DRONE     DANGER        WARNING          SAFE           │
│   🤖 ─────|──────────|───────────────|─────────────►    │
│       0   1.0m       2.0m                                │
│           (Red)      (Yellow)        (Green)             │
│                                                           │
└──────────────────────────────────────────────────────────┘
```

---

### obstacle_tracker_node

Multi-object tracking with motion prediction.

**Features:**
- Simple tracking based on position association
- Velocity estimation using position history
- Threat level calculation based on distance + motion
- Track lifecycle management (confirm/delete)

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/obstacles/positions` | `geometry_msgs/PoseArray` | 3D detections |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/threat_level` | `std_msgs/Float32` | Overall threat (0-1) |
| `/tracked_obstacles` | `MarkerArray` | Tracked object markers |
| `/obstacle_danger` | `std_msgs/Bool` | Danger flag |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_track_age` | float | 1.0 | Track timeout (s) |
| `association_threshold` | float | 0.5 | Match distance (m) |
| `min_hits` | int | 3 | Frames to confirm |
| `max_miss` | int | 5 | Frames to delete |
| `danger_distance` | float | 1.0 | Threat zone (m) |
| `warning_distance` | float | 2.5 | Caution zone (m) |

**Threat Level Calculation:**
```python
threat = 0.0
for obstacle in tracked:
    if distance < danger_distance:
        threat = max(threat, 1.0)
    elif distance < warning_distance:
        threat = max(threat, 0.5 * (warning - distance) / (warning - danger))
```

---

## Configuration

### perception.yaml

```yaml
# YOLOv8 Configuration
model:
  path: "yolov8n.pt"
  device: "cuda"

detection:
  confidence_threshold: 0.5
  publish_rate: 30.0
  visualize: true

# Target classes (COCO IDs for indoor obstacles)
target_classes: [0, 56, 57, 58, 59, 60, 62, 63]

# Depth fusion
depth:
  min_distance: 0.2
  max_distance: 10.0
  danger_distance: 1.0
  warning_distance: 2.0

# Tracking
tracking:
  max_track_age: 1.0
  association_threshold: 0.5
  min_hits: 3
  max_miss: 5

# Camera intrinsics (Gemini 2L @ 640x400)
camera:
  fx: 380.0
  fy: 380.0
  cx: 320.0
  cy: 200.0
```

---

## Usage

### Launch with Full System

```bash
ros2 launch drone_bringup full_system.launch.py
```

### Launch AI Perception Only

```bash
ros2 launch drone_perception_ai perception_ai.launch.py
```

### Individual Nodes

```bash
# YOLO detector
ros2 run drone_perception_ai yolo_detector_node.py

# Depth fusion
ros2 run drone_perception_ai depth_fusion_node.py

# Obstacle tracker
ros2 run drone_perception_ai obstacle_tracker_node.py
```

### Monitoring Detection

```bash
# View detection rate
ros2 topic hz /yolo/detections

# Check threat level
ros2 topic echo /threat_level

# View in RViz
rviz2  # Add MarkerArray display for /obstacles/markers
```

---

## Performance

### GPU Requirements

| Model | GPU Memory | Inference Time | Recommended |
|-------|------------|----------------|-------------|
| YOLOv8n | ~1 GB | ~15ms | ✅ Default |
| YOLOv8s | ~2 GB | ~25ms | ✅ Jetson Orin |
| YOLOv8m | ~4 GB | ~40ms | Desktop only |

### Resource Usage (Jetson Orin NX)

| Component | CPU | GPU | Notes |
|-----------|-----|-----|-------|
| YOLO Detector | 15% | 30% | TensorRT optimized |
| Depth Fusion | 5% | 0% | CPU only |
| Obstacle Tracker | 3% | 0% | CPU only |

---

## Model Management

### Default Model (Auto-download)
The `yolov8n.pt` model is automatically downloaded on first run.

### Custom Models
Place models in the workspace root or specify full path:
```python
self.declare_parameter('model_path', '/path/to/custom_model.pt')
```

### TensorRT Optimization
For production on Jetson:
```bash
# Export to TensorRT
yolo export model=yolov8n.pt format=engine device=0
# Use .engine file in model_path parameter
```

---

## Dependencies

- `rclpy`
- `sensor_msgs`
- `geometry_msgs`
- `visualization_msgs`
- `cv_bridge`
- `image_transport`
- `ultralytics` (YOLOv8)
- `opencv-python`
- `numpy`

### Installation

```bash
pip3 install ultralytics opencv-python numpy
```
