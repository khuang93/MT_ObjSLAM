# MT_ObjSLAM

Dense object SLAM based on InfiniTAM, with persistent per-object reconstruction and loop-closure experiments. The `dev` branch provides a reproducible build workflow around the original C++ implementation.

## Quick start

Clone the project and initialize the build dependency used by the GUI:

```bash
git clone --recurse-submodules https://github.com/khuang93/MT_ObjSLAM.git
cd MT_ObjSLAM
./scripts/bootstrap.sh
cmake --preset cpu-release
cmake --build --preset cpu-release
```

The executables are written to `build/cpu-release/bin/`. The headless target is `TrackerMapper_CLI`; the Pangolin target is `TrackerMapper`. A build without the GUI can be configured with `-DMT_OBJSLAM_BUILD_GUI=OFF`.

The main build options are:

- `WITH_CUDA=OFF|ON` — enable the legacy InfiniTAM CUDA path. For CUDA builds, set `MT_OBJSLAM_CUDA_ARCHITECTURES` to the target compute capability (for example `120` for RTX 5090), especially when configuring inside Docker or WSL where CMake cannot query the GPU.
- `WITH_OPENMP=ON|OFF` — enable OpenMP acceleration.
- `WITH_PNG=ON|OFF` — enable PNG image input.
- `WITH_FFMPEG=OFF|ON` — enable the optional FFmpeg input path.
- `WITH_GLUT=OFF|ON` — enable the legacy InfiniTAM sample applications; it is off for the modern MT_ObjSLAM targets.
- `MT_OBJSLAM_FETCH_PANGOLIN=ON` — fetch Pangolin during CMake configure if the submodule is unavailable.

The compatibility scripts in `build_scripts/` use an out-of-source Ninja build. For example:

```bash
./build_scripts/build.sh
WITH_CUDA=OFF ./build_scripts/cmake_build_test_noCUDA.sh
cmake --preset cuda-release
cmake --build --preset cuda-release
```

## Docker

The CPU image installs system dependencies, supplies Pangolin when a checkout has not initialized the submodule, configures the project, and builds both application targets. The CUDA image uses CUDA 12.8 and targets Blackwell (`120`) by default; set `CUDA_ARCHITECTURES` to another compute capability when building for a different GPU:

```bash
docker build -t mt-objslam:cpu .
docker run --rm -it -v "$PWD/datasets:/datasets:ro" mt-objslam:cpu TrackerMapper_CLI /datasets/example 100
```

Docker Compose provides the same CPU workflow and an optional NVIDIA CUDA profile:

```bash
docker compose build mt-objslam
docker compose run --rm mt-objslam TrackerMapper_CLI /datasets/example 100
docker compose --profile cuda build mt-objslam-cuda
```

Mount a dataset with `DATASET_DIR=/path/to/dataset`. The GUI requires a host display; set `DISPLAY` and pass the appropriate X11 socket/device mounts when running it.

## Running the application

```text
TrackerMapper [Path_To_Dataset] [Frame_Number] [skipNumberOfFrames] [saveSTL?] [STL_Frequency] [background cleanup?] [object cleanup?] [object tracking?]
```

`Path_To_Dataset` can point to a TUM RGB-D, Teddy, or prepared `RealisticRenderingDataset` directory. The dataset folder name selects the reader, so keep the original dataset folder names intact.

- `Frame_Number` is the number of frames to process.
- `skipNumberOfFrames` skips frames in the TUM reader.
- `saveSTL` enables STL export when non-zero.
- `STL_Frequency` controls how often STL output is written.
- The final three flags control background cleanup, object cleanup, and object tracking.

### Running with CUDA

The `cuda-release` preset builds the CUDA tracker and reconstruction engine.
The multi-object raycasting and voxel cleanup stages still use the CPU.
Configure a CUDA toolkit and compute capability compatible with your GPU, then
run the GUI from the repository root:

```bash
cmake --preset cuda-release
cmake --build --preset cuda-release
./build/cuda-release/bin/TrackerMapper /path/to/rgbd_dataset_freiburg1_desk2/ 6
```

Under WSL, if CUDA initialization crashes in `libnvidia-ptxjitcompiler.so.1`,
check that the Windows driver's PTX JIT compiler is used instead of a separate
Linux driver package. Locate the WSL driver directory containing that library
and prepend it to `LD_LIBRARY_PATH` before launching:

```bash
wsl_ptxjit=$(find /usr/lib/wsl/drivers -name libnvidia-ptxjitcompiler.so.1 -print -quit)
if [ -n "$wsl_ptxjit" ]; then
  export LD_LIBRARY_PATH="${wsl_ptxjit%/*}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
```

## Evaluation data

The prepared segmentation dataset used by the original thesis is available at: https://polybox.ethz.ch/index.php/s/JzVV2ZlGzMvVitW

## Historical baseline

The repository remains an InfiniTAM-era research baseline. The CMake presets and Dockerfiles are the supported development path; `SetupEnv` retains the original workstation notes for historical reference.

### Generating masks for TUM RGB-D

The public TUM RGB-D sequences do not include object instance masks. Generate
compatible masks with the optional Ultralytics segmentation tool.

Install dependencies with: python -m pip install -r requirements-masks.txt

Then run: python scripts/generate_masks.py C:\path\to\rgbd_dataset_freiburg1_desk2 --device cpu

The default YOLO26 nano segmentation checkpoint is downloaded automatically
by Ultralytics on first use. It writes one 640x480 integer mask per detected
instance to pixel_label, which is the format expected by the legacy TUM
reader. Use --model yolo11n-seg.pt for the stable YOLO11 checkpoint, or
provide a fine-tuned checkpoint for objects outside the pretrained classes.
Use --classes to restrict detections to selected COCO class IDs.
