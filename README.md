# Camera Calibration

Sample tool to obtain the **K** and **D** OpenCV camera matrices for
either **fisheye** or **pinhole** FPV cameras commonly used for visual odometry.

You need OpenCV installed on your PC and a substantial set of checkerboard photos
from the camera you want to calibrate.

## Prerequisites

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libopencv-dev
```

## Build

From the project root:

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

The executable is written to `bin/camera_calibration`. Paths to `config.json` and `testdata/` are resolved relative to the project root (parent of `bin/`), so you can run the program from any working directory.

## Configure

Edit [`config.json`](config.json) before calibration:

| Field | Description |
|-------|-------------|
| `mode` | `"pinhole"` or `"fisheye"` |
| `board_width`, `board_height` | Number of **inner** chessboard corners (not squares). For N squares along an edge, use N − 1. |
| `cell_width_mm`, `cell_height_mm` | Cell size in millimeters (width along X, height along Y; use equal values for square cells). |
| `images_glob` | Path to calibration images (default: `testdata/*.png`) |

Example: a board with 8 squares along the width has `board_width: 7` inner corners.

## Test images (`testdata/`)

Create the folder and add your calibration frames:

```bash
mkdir -p testdata
```

Place **PNG** files in `testdata/` (e.g. `frame_001.png`, `frame_002.png`, …).
The directory is not tracked in git; only your local copies are used.

### What to capture

- **Quantity:** at least **3** images for pinhole and **10** for fisheye; aim for **20–30+** varied views for a solid calibration.
- **Coverage:** move the board to the **center**, **edges**, and **corners** of the frame; include **tilted** views (pitch/yaw) and slight **in-plane rotation**.
- **Quality:** full board visible, sharp focus, good contrast, no motion blur; keep the same lens zoom/focus you will use in production.
- **Consistency:** print or display a board whose inner corner count and cell sizes match `config.json`.

Supported pattern: standard chessboard detected with `cv::findChessboardCorners`.

## Run

```bash
./bin/camera_calibration
```

Or:

```bash
cd bin && ./camera_calibration
```

On success the program prints the number of valid views, RMS reprojection error, and the **K** / **D** matrices to the console.

## Result

Calibration output is saved to:

**`testdata/result.yaml`**

The file includes:

- `mode`, `rms`, `board_width`, `board_height`, `cell_width_mm`, `cell_height_mm`, `image_count`
- `K` — 3×3 intrinsic matrix
- `D` — distortion coefficients (5 for pinhole, 4 for fisheye)

Load it in OpenCV with `cv::FileStorage`, for example:

```cpp
cv::FileStorage fs("testdata/result.yaml", cv::FileStorage::READ);
cv::Mat K, D;
fs["K"] >> K;
fs["D"] >> D;
```

## Troubleshooting

- **`Failed to open config`** — run a freshly built binary from this repo; `config.json` must exist in the project root.
- **`No images matched`** — create `testdata/` and add `.png` files, or adjust `images_glob` in `config.json`.
- **`Skipped (no board)`** — wrong `board_width` / `board_height`, poor lighting, or partial board in frame.
- **`Need at least N valid views`** — add more successful detections or fix board parameters.
