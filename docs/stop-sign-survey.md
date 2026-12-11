# Face-up stop-sign survey

The PX4 SITL drone uses its own downward camera at 320 × 240 and 10 Hz. Stock COCO YOLO26n recognizes the sign. The YOLO box midpoint selects the inspection point. The calibrated camera and known 1.5 m octagonal face locate that point in metres. A green circle shows the measured midpoint against the white camera-center cross. The flight mode receives the observation timestamp, measured point on the sign, confidence and YOLO box offset. The Gazebo world defines the default sign placement. The replay fixture records the placement for evaluation.

A hold needs a fresh complete sign observation with the YOLO midpoint within 20 horizontal and 15 vertical pixels of the camera center, aircraft speed below 0.25 m/s and altitude within 0.25 m of 5 m. The conditions must hold for two continuous simulation seconds. Losing the sign before confirmation returns the aircraft to its interrupted pass. The ArUco marker serves the separate landing phase.

On desktop, the dashboard shows the raw camera, live detector output and flight path from left to right. When the centered hold begins, the detector panel pins the annotated frame that started the hold. The **Sign found** marker shows the aircraft location during the hold. An interrupted attempt clears the photo, and a successful capture stays visible through landing and return.

## Install

Build and deploy both missions from the repository root.

```sh
./demo build --namespace my-mission
./demo deploy --namespace my-mission --images images.lock.json
```

Connect QGroundControl and open the dashboard using the addresses printed by the launcher. The flight mode menu offers **DemoWaypoints**, **SignSurvey**, and **ReturnToStart** in QGroundControl. The world starts with the face-up sign at the early placement. Select **SignSurvey** to fly this scene manually. [Connection instructions](../README.md#connect-to-the-simulator)

## Record a flight

Connect QGroundControl and wait for **Ready for the next run**. Start an isolated Chrome session with a local DevTools port. From the repository root run the harness once per scene, choosing a new output directory each time. While the aircraft is disarmed, the harness restores the world’s default sign for `early`, places it 3.5 m north of the first lane for `middle`, moves it farther along the route for `late`, or removes it for `empty`. The `middle` placement gives the drone a view of the sign on its first pass and room to move sideways to center over it. The harness flies the survey, records the dashboard, and flies the separate return to start. It requires Python, Node.js 22 or later, and OpenShift CLI access. Install ffmpeg when using `--record-dashboard-video`.

```sh
python3 tests/survey_sitl/run.py early --namespace my-mission --release px4-mission \
  --chrome-debug-url http://127.0.0.1:9227 \
  --output /tmp/sign-early --record-dashboard-video --confirm-sitl
python3 tests/survey_sitl/evaluate.py /tmp/sign-early
```

The replay uses `--ground grass-gravel` by default. Pass `--ground plain` to reproduce the original background. Repeat with `middle`, `late`, and `empty` for the other scenes. The evaluator reads frame-level detections, the independently recorded Gazebo trajectory, the rendered dashboard and PX4 mission events. The fixture uses the same aircraft, camera and model for all four scenes.

## Model

The stock model image contains [models/coco-yolo26n.onnx](../models/coco-yolo26n.onnx). The 640 × 640 end-to-end ONNX model comes from the Ultralytics assets release tagged v8.4.0. Its SHA-256 is `2e947b787d9e787b93a16772a5f55b1d4d8c4d86f53146149c5d6a642442d6f7`. The sign mesh and texture are local demo assets. [Upstream model](https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26n.onnx)

### Deploy a separate model

For the RHOAI demo, the handoff is a promoted model image digest and the SHA-256 of the ONNX file inside it. The training pipeline can publish those two values after its accuracy checks. The operator selects when to send them to the simulator. The live camera check confirms that the exported model runs with the onboard detector.

Export a model that accepts one RGB float32 tensor shaped `[1,3,640,640]`, with pixel values scaled to 0–1. Its first output must contain end-to-end detections shaped `[1,N,6]`. Each row contains the two box corners in input pixels, confidence, and class ID. Include the ONNX `names` metadata as a mapping from integer class IDs to labels, with a `stop sign` entry.

Every survey model loads from an OCI image. A normal `./demo build` and `./demo deploy` selects the stock image from the generated lock. To publish a replacement, use the same file layout. Package the validated ONNX file as `/models/model.onnx`, readable by an arbitrary OpenShift user ID. The image must run on the mission worker (amd64) and provide a POSIX shell, `sha256sum`, and the standard file utilities in Alpine. For example, put the following Containerfile beside the exported `model.onnx`:

```dockerfile
FROM docker.io/library/alpine@sha256:49340b346798875b5592e5d420241f2f9cfba5f47e62ebb1446a1b34734e898f
COPY --chmod=0444 model.onnx /models/model.onnx
USER 1001
```

Build and push this image to a registry that the mission service account can pull from. In your deployment values file, set `image` to the pushed image's digest reference. Set `sha256` to the 64-character SHA-256 of the exported ONNX file. Keep any existing settings, such as your DDS domains, in this file.

```yaml
survey:
  externalModel:
    image: "quay.io/YOUR_ORG/survey-model@sha256:IMAGE_DIGEST"
    sha256: "ONNX_FILE_DIGEST"
```

Build and deploy the mission software from this revision once. For subsequent model pushes, use that image lock and deploy the new selection. You can run this command while the simulation is in flight.

```sh
./demo deploy --namespace my-mission --images images.lock.json --values model-release.yaml
```

For each push, a staging Job on the mission worker copies the ONNX file to a temporary file on the 1 GiB model volume. It checks the copy's SHA-256 once and renames it to the Job's own filename. The detector mounts the volume read-only. When both the selected Job's filename and a camera frame are available, it tries the model on that frame in the background. On first install the downward camera supplies the frame, and the mission pod becomes ready after the first scored observation. During an update the current detector keeps scoring.

After validation, the detector finishes its current frame and switches models. The next scored frame can give a different result during the same flight. The mission and simulator pods keep running, and the saved start and flight counters persist. Helm manages the selection and staging Job in a separate release named `px4-mission-model`. A model-only push upgrades that release. A change to the mission or simulator manifest still requires a landed, disarmed vehicle.

A model-only deploy finishes when the selected model has scored a live frame. A workload install or upgrade also waits for the full demo to become ready. The detector panel shows its short hash during the survey. Dashboard `/status` includes the full `model.active_sha256`, the requested release, update state, and any validation error. Recorded survey observations include the model hash for each scored frame. To check session continuity in SITL, record the mission pod UID, `mission.start_ned`, and `mission.completed_runs` before the switch. Check the UID and saved start again after the new hash appears. The counter advances when that flight completes.

If staging fails, inspect the Job named in the selection ConfigMap (`stagingJob` in `release.json`). If the candidate fails validation, the current detector keeps scoring. On first install a failed image pull or invalid model leaves the mission unready and the launcher reports the error. Apply previous values to roll back, or omit the model override to reselect the stock image from the original lock. To retry a failed Job for the same release, select another valid digest and then reapply the corrected release. Each successful push uses one model file’s worth of space until the mission Helm release is removed. If the detector process restarts, it loads the current selection.
