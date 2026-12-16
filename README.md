# GalaxyXR-CameraProbe

## V5.1 P0: Raw stereo depth recording, 90+ Hz pose history, async dataset writer, and manifest (pre-RGB)

Branch `v5.1-gemini-dev` (PR target: `v5.1-sensor-fusion`, baseline commit SHA: `e5ca4905a2f79c5d17cc3b3999011e74ea11535a`) extends the V4.9 `xrscene_mesh` C++ engine with a dedicated raw stereo depth recording mode designed for offline sensor fusion, while keeping all V4.9 live reconstruction modes, dependencies, and JNI entry points intact as fallbacks.

### New components
- **`AsyncDatasetWriter` (`app/src/main/cpp/AsyncDatasetWriter.h/.cpp`)**: Non-blocking background dataset writer with a strict **128 MiB** RAM queue + in-flight cap, explicit **drop-newest atomic stereo pair** overflow policy, **1.5 GiB** POSIX `statvfs()` free-disk floor that explicitly accounts for queued + in-flight + recently written bytes before admitting new work, atomic `.tmp` → `rename()` commits for binary files and CSV streams, periodic non-blocking CSV flushing, and post-write `disk_write_steady_ns` metadata stamping published strictly after sibling binary files succeed.
- **`PoseHistory` (`app/src/main/cpp/PoseHistory.h/.cpp`)**: Thread-safe bounded ring buffer (8,192 samples ≈ 91 s at 90 Hz) recording 90+ Hz `VIEW`-in-`LOCAL` OpenXR poses. Historical pose queries first attempt runtime `xrLocateSpace(viewSpace, localSpace, exposureTimestamp)` and automatically fall back to shortest-path quaternion SLERP + linear position LERP with explicit `lower`/`upper` sample timestamps, `bracket_span_ns`, and offsets. Explicitly classifies `runtime_locate`, `history_exact`, `history_interpolated`, `history_extrapolated_clamped` (disabled by default: `maxBoundaryClampOffsetNs = 0`), `history_span_exceeded`, `invalid_pose`, and `unavailable`. Never silently substitutes the current headset pose when `exposureTimestamp == 0`.
- **`DatasetManifest` (`app/src/main/cpp/DatasetManifest.h`)**: Atomically writes machine-readable `dataset_manifest.json` containing schema version, app version, Git commit SHA, V4.9 baseline SHA, Android device & OpenXR runtime info, supported/enabled extensions, requested/actual capture frequencies, depth format/conventions (meters, IEEE-754 float32 little-endian, uint8 confidence, unmodified row-major native runtime pixel order, right-handed `+Y` up / `-Z` forward `LOCAL` space), distinct clock-domain declarations (`XrTime` vs `steady_clock`), frame/pose/writer counts, duration, and completion status.
- **Dedicated raw stereo depth recording mode (`scene_mesh.cpp`)**:
  - Configurable acquisition interval targeting **10 FPS (100 ms)** with drift-compensated scheduling (retrying on the next 90 Hz frame on `XR_ERROR_DEPTH_NOT_AVAILABLE_ANDROID` or duplicate exposure).
  - Removes the V4.9 30/48/64 keyframe pair cap and 32/64/80 MiB raw byte cap.
  - Exports **unfiltered, unnormalized, unmodified** `float32` raw depth (`depth_frame_XXXXXX_(left|right)_raw.f32`) and `uint8` raw confidence (`depth_frame_XXXXXX_(left|right)_raw.u8`) verbatim per eye alongside `raw_depth_frames.csv`, `poses_view.csv`, `dataset_manifest.json`, and `report.txt`.
- **Backward-compatible JNI & fallback (`MeshActivity.java`, `MainActivity.java`)**:
  - Preserves V4.9 `scanNative(String, int, boolean)` and `cancelNative()` unchanged as the default fallback path.
  - Adds `recordRawDepthNative(String, int, int)` and `getRecordingStatusNative()`, routed via `MeshActivity` intent extra `mode=raw_depth` and exposed as **V5.1 Raw stereo depth 10 FPS (60 sec / 30 sec)** buttons in `MainActivity.java` with full ZIP export support (including `dataset_manifest.json`).

### Assumptions, API limitations, and validation scope
- **`MeshActivity.java` vs `MeshActivity.kt`**: On `v5.1-gemini-dev`, the activity is Java (`MeshActivity.java`), not Kotlin; extended in place to preserve exact JNI signatures.
- **Clock domains & shared stereo `exposureTimestamp`**: Native OpenXR `XrTime` (`*_xr_time_ns`) and host `std::chrono::steady_clock` (`*_steady_ns`) are kept strictly separate and never assumed to share a clock domain. `XR_ANDROID_depth_texture` rev 1 exposes a single shared stereo `exposureTimestamp`, while `views[0]`/`views[1]` carry independent per-eye poses and FOVs; per-eye exposure timestamps are never fabricated.
- **Standalone `XR_ANDROID_depth_texture` without `XR_ANDROID_scene_meshing`**: Raw depth mode omits `XR_ANDROID_scene_meshing` to avoid 2-second submesh extraction stalls during 90+ Hz pose capture. Standalone activation remains to be verified on Galaxy XR hardware.
- **Raw swapchain flag fallback**: Swapchain creation tries `RAW | RAW_CONFIDENCE`, then `RAW | RAW_CONFIDENCE | SMOOTH | SMOOTH_CONFIDENCE`, then `RAW`, falling back to smooth (`depth_stream=smooth_fallback`) with an explicit warning only if raw flags are rejected.
- **Atomic `.tmp` durability tradeoff**: Per-file `fsync()` is omitted to sustain ~40 files/s (~10 MiB/s) without flash stalls; normal I/O errors never leave partial final files, though abrupt power loss before OS writeback is not guaranteed durable.
- **Automated validation (verified)** vs **Physical Samsung Galaxy XR validation (pending)**:
  - *Automated*: Host C++ unit tests (`test_async_dataset_writer`, `test_pose_history`, `test_dataset_manifest`, `test_tsdf`, `test_room_mesh`, `test_hybrid_fusion`) and GitHub Actions Android APK build (`gradle assembleDebug`, NDK 27, OpenXR loader 1.1.63).
  - *Hardware-required*: On-headset verification of standalone `XR_ANDROID_depth_texture` activation, actual 90+ Hz `VIEW` pose cadence, sustained 10 FPS raw depth rate, runtime historical `xrLocateSpace` retention window, pixel row ordering, and V4.9 fallback regression check on physical Galaxy XR.

Host tests:
```sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pthread -Iapp/src/main/cpp app/src/main/cpp/AsyncDatasetWriter.cpp tools/test_async_dataset_writer.cpp -o /tmp/test_async_dataset_writer && /tmp/test_async_dataset_writer
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pthread -Iapp/src/main/cpp app/src/main/cpp/PoseHistory.cpp tools/test_pose_history.cpp -o /tmp/test_pose_history && /tmp/test_pose_history
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Iapp/src/main/cpp tools/test_dataset_manifest.cpp -o /tmp/test_dataset_manifest && /tmp/test_dataset_manifest
```

## V4.9: extended scanning and combined surface exports

Start **V4.9 Room scan (60 sec)** for a balanced room capture. **Extended scan (90 sec)** is intended for additional angles or larger spaces; **Quick scan (30 sec)** keeps the previous duration available. Stay seated and look around slowly with passthrough visible, keep the app in focus, and wait for reconstruction to finish. Export the native mesh ZIP only if you choose to share the room geometry.

| Capture | Raw 1 cm voxel cap | Stereo keyframe pair cap | Retained buffer budget |
|---|---:|---:|---:|
| 30 seconds | 3,000,000 | 30 | 32 MiB |
| 60 seconds | 4,500,000 | 48 | 64 MiB |
| 90 seconds | 5,000,000 | 64 | 80 MiB |

Actual retained keyframe count depends on depth cadence, stream availability and buffer sizes. The frame interval is derived from total duration and available byte budget to distribute keyframes over the full recording, rather than using up the whole budget early. The sparse TSDF budget is 750k seed bins and 3M lattice nodes. Larger captures may require more memory, processing time and archive storage; these limits are experimental and are reported, not promises of full retention.

- Preserves all V4.8 outputs and adds **combined_height.ply** (blue low/red high), **combined_provenance.ply** (cyan depth fusion, gold native gap geometry) and **combined_semantic.ply** (floor/ceiling/wall/table labels supplied by the runtime for native vertices; other/unlabeled depth is gray). No photographic colors or speculative semantic labeling.
- Keeps the TSDF surface intact, screens native triangles with an exact triangle-distance BVH at their three corners and centroid (7 cm exclusion), rejects repeated free-space contradictions, and subdivides partially covered native faces once to preserve additional seam-adjacent detail. This is a sample-based proximity test, not a proof of non-overlap.
- Original coordinates are preserved. Midpoints are interpolated on existing native triangles only. Seam gaps, T-junctions, disconnected components and possible duplicate or misaligned surfaces remain; the output is not stitched, watertight, calibrated for dimensional accuracy or suitable for direct printing.
- On failure, preceding raw, hybrid and TSDF outputs remain available. Reconstruction is cancellable and bounded.

Host replay of the latest V4.8 device capture: 270,794 original TSDF triangles, 46,452 screened native gap triangles, 317,246 combined triangles. 3,942 partially covered native faces were subdivided, and 2,283 candidate triangles were rejected on free-space evidence. Approximate triangle area was 11.04 m² depth-derived plus 38.74 m² native fallback (sum of faces, not unique room surface coverage). Device execution of V4.9's longer captures remains to be tested.

Host tests:
```sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Iapp/src/main/cpp tools/test_room_mesh.cpp -o /tmp/test_room_mesh
/tmp/test_room_mesh
```

## V4.8: bounded depth-derived volumetric reconstruction (experimental)

Choose **V4.8 Volumetric + hybrid capture (30 sec)**, remain seated and slowly scan the room, then wait for processing and export **Export native mesh ZIP**. The original V4.7 outputs are preserved.

- Keeps native 1 cm measured voxel cloud, native runtime triangle mesh, V4.7 blue/green/gold hybrid cloud and up to 30 stereo depth keyframes.
- Seeds a sparse 2 cm lattice from accepted measured (blue/green) depth cells, excluding gold mesh-derived fill. Integrates axial truncated signed distances in a 6 cm band; confidence-weighted, edge-aware bilinear depth sampling, at most one vote per stereo exposure, at least two distinct supporting exposures. Repeated free-space contradictions and high signed-distance variance suppress unreliable lattice nodes. Occluded points do not count as contradictions.
- Extracts a shared-edge triangle surface using consistent tetrahedra only where lattice values are observed. **tsdf_mesh.ply** holds the resulting triangles and **tsdf_cloud.ply** holds the same zero-crossing vertices, colored cyan (derived geometry, not measured RGB or independent samples).
- The experimental surface is not filled across unknown regions; use the independently exported native scene mesh and V4.7 hybrid cloud for broader coverage. No automatic pose correction, structural snapping, watertightness or calibrated absolute accuracy is claimed.
- Explicit bounds: 500k seed bins, 2M lattice nodes, 1.2M vertices, 2.2M triangles. Preserves previous outputs if the TSDF budget is exceeded or processing fails. Releases the original large voxel map before creating the lattice.

Offline replay on one V4.7 device recording: 29 saved stereo pairs, 242,961 seed bins, 734,045 candidate lattice nodes, 195,611 valid nodes, 138,112 extracted vertices and 249,167 triangles. The median distance to the native mesh was 3.47 cm for sampled TSDF vertices vs 3.89 cm for sampled V4.7 measured depth points; this is approximate agreement with a reference, not an accuracy or coverage comparison. The new mesh has holes and disconnected pieces, with reduced coverage in areas without repeated consistent depth measurements. Device performance remains untested.

Host-side tests:
```sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Iapp/src/main/cpp tools/test_tsdf.cpp -o /tmp/test_tsdf
/tmp/test_tsdf
```

## V4.7: precision hybrid reconstruction

Based on verified V4.6 Galaxy XR native scene-mesh and 320×320 stereo depth capture. Choose **V4.7 Precision hybrid capture (30 sec)**, stay seated and look slowly around the space. Allow additional processing after the scan, then export the native mesh ZIP.

- Preserves the runtime triangle mesh and the original confidence-weighted 1 cm voxel cloud separately.
- Increases the native voxel capacity to 3 million; saves up to 30 stereo depth keyframes (32 MiB limit for their original runtime buffers).
- Reprojects each depth voxel centroid into the captured keyframes. The two eyes of a single exposure count as one temporal vote. Points seen in observed free space are considered inconsistent; occluded points are not penalized.
- Accepts points within 5 cm of the native mesh if a keyframe agrees and none contradict it, or points with at least two supporting distinct exposures and fewer contradictions than supports even when the mesh is absent or disagrees.
- Samples native triangles at approximately 2 cm for uncovered areas, excluding conflicting free-space evidence and locations close to accepted depth occupancy. This is a separate source, not additional measured depth. No point is snapped onto the mesh.
- Exports **hybrid_cloud.ply** with blue (mesh-supported depth), green (repeat-supported depth beyond mesh), gold (mesh-derived gap samples), alongside scene_mesh.ply, native_depth.ply, depth metadata, retained depth images and report. Colors indicate provenance, not real RGB. Original native mesh and native depth remain available even if hybrid processing fails.

Offline prototype on one V4.6 scan (five alternating retained stereo pairs reconstructed at 1 cm, five held out): 84,036 unfiltered candidate voxels, 44,501 retained; median distance to runtime mesh 4.94 → 2.41 cm, held-out support 35.2 → 48.9%, held-out free-space contradiction 10.2 → 6.2%. This is consistency evidence, not a calibrated accuracy measurement, and filtering can remove legitimate details. The test uses an approximate nearest-triangle search; the native implementation uses a bounded exact triangle search. V4.7 subsequently completed successfully on Galaxy XR. The hybrid cloud is not a watertight print-ready mesh or TSDF reconstruction.

Future direction: structured architectural planes and semantic object geometry as a separate output, informed by public SceneScript research; edge-aware RGB/depth fusion when camera calibration is verified. The measured point cloud remains the primary output.

Host-side geometry test:
```sh
g++ -std=c++17 -O2 -Wall -Wextra -Iapp/src/main/cpp tools/test_hybrid_fusion.cpp -o /tmp/test_hybrid_fusion
/tmp/test_hybrid_fusion
```


Native Android XR camera and depth-sensor research toolkit for the Samsung Galaxy XR, with the long-term goal of enabling spatial capture, point-cloud generation and textured 3D reconstruction.

## Project objective

GalaxyXR-CameraProbe investigates which environmental cameras and depth streams are accessible to third-party applications through Android Camera2. It provides a reproducible way to enumerate sensors, inspect camera metadata, capture frames and export measurements for analysis. The project is intended to establish the acquisition and calibration pipeline needed for a native Galaxy XR 3D scanner, without relying on converted Meta Quest applications.

## V4.6 combined native mesh and depth (experimental)

V4.5 device testing confirmed Galaxy XR supports native scene meshing, producing 20,337 vertices and 27,645 faces in 334 submeshes. V4.6 keeps the working mesh-only capture and adds native depth to the same OpenXR LOCAL reference space. The native depth API is used directly rather than pairing a separate Jetpack render viewpoint with a depth buffer.

- Start **V4.6 Combined native mesh + depth (30 sec)** on the main camera-probe screen.
- Stay seated and look slowly around the room. The capture stops automatically; exit if passthrough is not visible.
- Press **Show native mesh report**, then **Export native mesh ZIP** and choose a destination.
- The archive retains `scene_mesh.ply`, `submeshes.csv`, and `report.txt`. When native depth works, it includes `native_depth.ply`, `depth_frames.csv` and up to ten stereo samples of raw and smooth data and confidence, as available (24 MiB raw buffer cap).
- Depth samples use the highest known supported resolution with a fallback, up to five acquisition attempts per second, confidence threshold 128 when confidence is present, and a 10 mm weighted voxel cloud with a two-million-voxel cap. The projection is provisional: axial depth and top-down pixel rows. The official [depth texture specification](https://developer.android.com/develop/xr/openxr/extensions/XR_ANDROID_depth_texture) describes top-left buffer order but its illustrative Y-axis formula differs, so both row orientations and radial depth are evaluated offline. No corrective fusion is applied yet.
- Blue/orange points indicate relative left/right-eye contributions. The image exposure timestamp, predicted display time, native depth poses, and FOV are captured explicitly. The pose is the runtime-supplied depth view pose, not assumed to be an independently verified exposure pose. Native scene mesh snapshot timing is recorded separately.
- Depth failures are logged and should not stop the working mesh pipeline. The original camera and Jetpack XR diagnostics remain available.

Offline projection comparison against the **same-session** native triangle mesh:

```sh
python tools/analyze_native_mesh_depth.py --self-test
python tools/analyze_native_mesh_depth.py XRNativeMesh-EXAMPLE.zip
```

Requires NumPy and SciPy. Scores use the exact point-to-triangle distance for a limited nearest-centroid candidate set, so nearest-surface search is approximate. Compare coverage and median/p90 distances across hypotheses; mesh holes, imperfect geometry and timing can inflate residuals. The build does not automatically align or deform geometry.

## V4.5 native scene meshing (experimental)

The existing camera and dense point-cloud pipeline is preserved. V4.5 adds a separate, unmanaged Full Space OpenXR activity running in its own Android process. It enumerates the runtime extensions, checks the scene-meshing system property, creates a tracker if supported, and requests snapshots inside a 12 x 8 x 12 metre box in OpenXR LOCAL space. The native scene mesh is not assumed to be the same coordinate frame as a separate Jetpack capture.

1. On the main camera-probe screen, press **V4.5 Native OpenXR scene mesh (30 sec)**.
2. Grant scene-understanding permission if requested and press the button again. Accept the capture notice.
3. Stay seated and slowly look around. Do not walk; exit if passthrough is not visible. The experiment ends automatically.
4. Press **Show native mesh report**. Press **Export native mesh ZIP** to save the report and any valid mesh. A report-only ZIP is useful if the extension is unsupported or tracking fails.

The latest nonempty tracking snapshot is exported as a binary little-endian triangle PLY in LOCAL reference space (metres), with transformed normals and vertex semantic labels when supported. The PLY contains meaningful triangular faces, unlike the prior point-only exports. Color-coded semantics are gray other, green floor, yellow ceiling, blue wall and orange table. Submesh UUIDs, tracking time, poses and counts are in `submeshes.csv`. Native data is bounded to 2 million vertices and 6 million indices per snapshot. No remote upload or automatic sharing is performed.

Device-specific support, graphics/session lifecycle, tracking density, bounds and the mesh coordinate convention remain to be validated. The native mesh is an approximate structural reference. It can constrain future dense cloud registration and refinement, but independently acquired coordinate systems must be aligned before fusion.

## V4.4 stereo projection calibration

The V4.4 branch extends the working V4.3 capture engine with typed XR viewpoint pose/FOV values, a per-pair stationary motion gate, and an archive containing the original per-eye and fused PLYs plus a blue-left/orange-right overlay. It also saves up to eight accepted stereo depth/confidence snapshot pairs (32 MiB raw payload cap) and typed pose/FOV CSV data, so projection hypotheses can be compared offline.

On the headset: open the spatial diagnostics, grant permissions, select **Start V4.4 stereo calibration (10 seconds)**, face a wall or room corner, and keep the headset as still as possible. When it ends, select **Export paired calibration ZIP**. The ZIP includes `stereo_overlay.ply` and paired frame buffers. Export before starting another scan, which clears the calibration.

To analyze an exported archive (Python 3 and NumPy):

```sh
python tools/analyze_stereo_calibration.py --self-test
python tools/analyze_stereo_calibration.py XRCalibration-EXAMPLE.zip
```

The analysis compares axial/radial depth and vertical row orientation hypotheses using reciprocal in-frustum projections and local point-to-plane residuals on continuous target surfaces. Coverage is reported with residuals; occlusion and depth/pose timing may still contribute error. Stereo agreement alone cannot prove the row orientation. The Android XR Depth.State API describes depth from the image plane, so axial depth remains the default. No automatic registration correction is applied.

Long-term: investigate native OpenXR [scene meshing](https://developer.android.com/develop/xr/openxr/extensions/XR_ANDROID_scene_meshing) and [depth textures](https://developer.android.com/develop/xr/openxr/extensions/XR_ANDROID_depth_texture) for runtime-generated geometry and depth-specific view metadata. Device support must be checked at runtime.

## Development status

| Capability | Status |
| --- | --- |
| Camera enumeration and metadata | Device tested |
| Camera 0 and 2 YUV frame acquisition | Device tested |
| Camera 0 environmental image export | Verified |
| RGB conversion and PNG Gallery export | Implemented on v2-depth; pending validation |
| Camera 3 DEPTH16 acquisition and visualization | Implemented on v2-depth; pending validation |
| ZIP diagnostic export and captured-image preview | Implemented on v2-depth; pending validation |
| RAW_DEPTH, full-resolution capture and continuous preview | Planned |
| Camera calibration, OpenXR pose synchronization and 3D reconstruction | Planned |

## Initial hardware observations

Four camera IDs (0–3) were enumerated on the tested Galaxy XR. Cameras 0 and 2 delivered 640 × 480 YUV frames in individual tests; a Camera 0 grayscale image was successfully exported and decoded. Both advertise larger output sizes, including 3000 × 3000. Camera 1 remains to be characterized. Camera 3 advertises depth output, including DEPTH16 at 240 × 320, but valid physical distance measurements have not yet been confirmed.

Camera IDs and capabilities may vary with firmware. The physical sensor roles, stereo relationship and calibration are not yet established. The tested device did not advertise concurrent operation of cameras 0 and 2.

## Getting started

1. Open the [GitHub Actions builds](https://github.com/anthkeller/GalaxyXR-CameraProbe/actions).
2. Select a successful build for the desired branch and download the APK artifact.
3. Extract and install the debug APK on the Galaxy XR.
4. Grant camera permission and keep the application in the foreground during each test.
5. Enumerate cameras and run individual camera tests. Tests automatically stop after approximately 12 seconds.

The main branch preserves the initial device-tested grayscale probe. The [v2-depth branch](https://github.com/anthkeller/GalaxyXR-CameraProbe/tree/v2-depth) contains experimental depth capture, RGB conversion, PNG export and ZIP export.

### Exporting V1 diagnostics

From a computer with ADB, retrieve the report and list captured files:

```sh
adb shell run-as com.anthkeller.xrcameraprobe cat files/report.txt
adb shell run-as com.anthkeller.xrcameraprobe ls -lh files
```

Export an individual PGM file using its actual filename:

```sh
adb exec-out run-as com.anthkeller.xrcameraprobe cat files/<filename>.pgm > capture.pgm
```

PGM preserves grayscale samples and may require a dedicated viewer or conversion to PNG. V2 adds an Export ZIP button and MediaStore PNG output for Gallery compatibility.

## Technical approach

- Native Android application written in Java using Camera2 and ImageReader.
- Sensor enumeration, stream configuration and camera-characteristic logging.
- Timestamped image samples and experimental packed DEPTH16 data export.
- GitHub Actions builds debug APKs using Java 17, Gradle and Android SDK 35; Android Studio is not required to download and test builds.

## Roadmap

1. Validate depth sensor output, units, confidence values and repeatability.
2. Characterize camera geometry, color streams, supported resolutions and synchronization.
3. Acquire headset 6DoF poses and align them with camera and depth timestamps.
4. Back-project calibrated depth measurements into 3D and accumulate registered point clouds.
5. Generate textured meshes and export formats such as PLY, OBJ and GLB.
6. Explore cross-device registration and fusion with other XR capture systems, including Meta Quest 3.

## Limitations and privacy

This is an experimental research project, not a production scanner. Advertised camera capabilities do not guarantee accessible or calibrated sensor data. Depth accuracy, camera synchronization and reconstruction quality remain unverified. Captures can contain private environmental imagery; review diagnostic archives before sharing them publicly.

This independent project is not affiliated with Samsung, Google or Meta.

