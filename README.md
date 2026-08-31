# Plate Inspection — ROS 2 Hole Detection Pipeline

A ROS 2 Humble pipeline for robust detection of holes in sheet metal plates using classical computer vision. The system is designed to work across different hole sizes, plate materials, and lighting conditions without retuning parameters.

---

## What this does

Given an RGB image of a sheet metal plate, the pipeline:

1. Normalizes contrast using CLAHE — making it robust to different lighting conditions
2. Binarizes the image using adaptive thresholding — no fixed brightness values
3. Automatically estimates hole size from the image itself using blob detection
4. Detects all circular holes using multi-scale Hough Circle Transform
5. Removes duplicate detections using Non-Maximum Suppression
6. Publishes an annotated debug image showing all detected holes

---

## Why it is robust

Most hole detection pipelines hardcode parameters like radius range or brightness thresholds. This breaks when you switch to a different plate or change the lighting. This pipeline avoids that by:

- **CLAHE** — normalizes local contrast per image tile, so holes always appear consistently dark regardless of lighting
- **Adaptive threshold** — computes binarization threshold per local region, not globally
- **Blob-based radius estimation** — measures hole size from the image itself, so large and small holes are both handled without changing any parameters
- **Multi-scale Hough** — runs detection at three radius scales and merges results, catching holes at image edges or with slight size variation

---

## Pipeline overview

```
RGB image (from camera or file)
        ↓
Grayscale conversion
        ↓
CLAHE — normalize contrast
        ↓
Gaussian blur — remove noise
        ↓
Adaptive threshold — binarize
        ↓
Blob detection — estimate hole size
        ↓
Hough Circle Transform × 3 scales
        ↓
Non-Maximum Suppression — remove duplicates
        ↓
Annotated debug image published to /plate/debug
```

---

## System requirements

- ROS 2 Humble (Ubuntu 22.04)
- OpenCV 4.x
- cv_bridge
- colcon build tools

---

## Build

```bash
# Clone the repo
git clone https://github.com/Samarthraman01/Control_one.git
cd Control_one

# Source ROS 2
source /opt/ros/humble/setup.bash

# Build
colcon build --packages-select plate_inspection

# Source the workspace
source install/setup.bash
```

---

## Run

### Option 1 — Use your own camera or Unity

Make sure your camera is publishing to `/test/color/image_raw` as `rgb8`, then run:

```bash
ros2 run plate_inspection plate_inspection_node
```

### Option 2 — Use a local image file

Use the included image publisher node to feed a static image into the pipeline:

```bash
ros2 run plate_inspection image_publisher_node \
  --ros-args -p image_path:=/path/to/your/plate.jpg
```

Then in a second terminal:

```bash
ros2 run plate_inspection plate_inspection_node
```

### Visualize results

```bash
ros2 run rqt_image_view rqt_image_view /plate/debug
```

---

## ROS topics

| Topic | Type | Description |
|---|---|---|
| `/test/color/image_raw` | `sensor_msgs/Image` | Input RGB image |
| `/plate/debug` | `sensor_msgs/Image` | Annotated output with detected holes |

---

## Nodes

### `plate_inspection_node`
Subscribes to the input image topic, runs the full detection pipeline, and publishes the annotated debug image. Detects holes of any size automatically.

### `image_publisher_node`
Reads a JPEG or PNG image from disk and publishes it repeatedly at 10 Hz to the input topic. Useful for testing without a live camera or Unity connection.

**Parameter:**
- `image_path` — absolute path to the image file (default: `/home/samarthws/test_plate.jpg`)

---

## Results

Tested on a 300×300 perforated metal plate image. The pipeline correctly detects all visible holes with accurate centers and radii, across the full image including edges.

### Before — raw input image
![Raw plate](docs/test_plate.jpg)

### After — all holes detected
![Detected holes](docs/detected_holes.png)

---

## Future work

- **Screw detection** — detect and classify screw heads (Phillips, hex) on the plate surface using texture-based features or a lightweight YOLO model
- **Plate segmentation** — isolate the plate from a complex background (surgical room, workshop) before running hole detection
- **Real-world dimensions** — convert pixel measurements to mm using camera intrinsics and known camera-to-plate distance. Camera parameters are available from Unity for exact ground-truth scaling
- **ROS 2 C++ publishers** — replace Python image publisher with a C++ node for lower latency
- **Multi-plate support** — handle scenes with multiple plates in one image

---

## Author

Samarth Raman Ghanate
M.Sc. Electromobility Engineering — FAU Erlangen-Nürnberg
[GitHub](https://github.com/Samarthraman01) · [Website](https://samarthraman01.github.io)
