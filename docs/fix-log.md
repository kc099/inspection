# RoboViz — Fix Log

A running, dated record of changes made in response to items tracked in [`docs/bug-review-findings.md`](bug-review-findings.md). Newest entries first. Each entry says what was changed, why, and what was deliberately *not* done (and why), so the reasoning survives even if the code changes further later.

---

## 2026-12-05 <a id="2026-12-05-1"></a>

### Fix: one camera's image freezes until restart (seen on CAM2); missing cameras and failing inspections never reject

`Services/CameraManager.cs`, `Services/TriggerService.cs`, `Services/RuntimeLog.cs` (new), `Services/IFrameSource.cs`,
`Models/InspectionResult.cs`, `App.xaml.cs`, `Views/MainWindow.xaml(.cs)`

**Symptom on the line:** the CAM2 tile stopped changing while CAM1 / CAM3 / CAM4 went on; only a restart of the program
brought it back. Nothing was logged (the Release build has no Debug output).

**Causes found in the code** (no log from the line exists, so which one hit CAM2 is not proven):

1. *Grab thread without a catch, and a crash handler that blocks the thread.* Each camera has its own grab thread
   (`GrabThreadProc`). An exception in it (SDK call, `ToBitmap`, clock sync) was not caught. `App.OnUnhandledException`
   then called `MessageBox.Show` *on that thread*. A box from a background thread has no owner window and can open behind
   the main window, unseen; the thread waited on it, and that camera delivered nothing more while the other threads ran
   on. The process only ends once the handler returns, so this looks exactly like "one camera frozen until restart".
2. *Camera errors swallowed, no reconnect.* Every `GetImageBuffer` result other than OK (e.g. the camera dropped off the
   network, stream errors) was treated like a timeout: loop again, forever, without a log line. A camera that
   disconnected or whose stream broke was never re-opened; only a restart opened it again.
3. Nothing showed it: the tile kept the last image, and a part without CAM2 was decided by CAM3 / CAM4 without a word.

**Now:**

- `CameraManager` grab thread: the body is in a try / catch (logged, rate-limited, the loop goes on). Errors from
  `GetImageBuffer` are counted; 20 in a row → the camera is re-opened. On timeouts `IsConnected` is checked every 5 s; the
  SDK's `DeviceExceptionEvent` (disconnect) is subscribed. Re-open = close, find the camera again by serial number,
  open, apply the same hardware-trigger / camera settings, start grabbing. Runs on the camera's own grab thread, retries
  after 2, 5, 10, then every 30 s. Frames with lost packets are logged (count since start), not dropped.
- `TriggerService` missing-camera watchdog: a camera that sends no frame for a part while another camera of its trigger
  group did is logged; after 3 such parts in a row the camera source is asked to re-open it (again every 10 parts). It is
  re-opened only if it really received nothing since the first miss (a camera that delivers, but too late for the part
  window, is only logged).
- **Decisions (user, 2026-12-05):** a missing camera never rejects a part: the cameras that delivered decide it (as
  before; now logged and shown). If all cameras of a group are missing there is no part and nothing fires. A camera whose
  inspection (or the processing around it) throws gives **PASS** for that part (`InspectionResult.PassAfterError`); the
  other cameras still decide. The part always completes (verdict + completion are guaranteed in a `finally`), so READY can
  never stay low because of one failed frame. Manual Analyze follows the same rule.
- `App.OnUnhandledException`: logs to `crash.log` and `runtime.log`; shows a box only on the UI thread. An exception
  nobody caught on a background thread now ends the program (as .NET does) instead of freezing one camera behind a box.
  All known thread entry points (grab threads, inspection workers, part-window timers) now catch their exceptions.
- Tiles show a status line (1 s timer): `NO FRAME from CAM n in last N part(s) since ...`, `DISCONNECTED`,
  `reconnecting (attempt n)`, `re-open failed ... next try ...`, then a dim `reconnected hh:mm:ss` for 10 minutes. A camera
  whose PASS came from an error shows `inspection error -> PASS by default: ...` under the tile.
- New `runtime.log` next to the exe: camera errors, disconnects, re-opens, lost packets, missing cameras per part
  (with the verdicts that decided the part), inspection failures with stack trace. Kept across restarts (unlike
  `gpu_init.log`), rolled over to `runtime.old.log` at 5 MB; repeating events are written at most once a minute with a count.

**Tested:** Debug / Release / Bench build. A scratch test ran the real `TriggerService` with a simulated camera source:
CAM2 missing for 4 parts (decided by CAM3 / CAM4, one re-open request after the 3rd), CAM2 / CAM3+CAM4 inspection
throwing (PASS for those cameras, part completes), only CAM2 delivering, recovery - all parts completed. The camera
re-open itself needs the real cameras: on the line, pull CAM2's network cable for ~10 s during a run and plug it back; the
tile and `runtime.log` should show the disconnect, the re-open attempts and `re-opened`.

**Not done / known:**

- The SDK's `StreamExceptionEvent` is not used (USB cameras only; the line cameras are GigE).
- The different masks for the same loaded image on CAM2 vs CAM3 / CAM4 are not changed: each slot is resized as it
  was trained (CAM2 top view vs side views), so the model sees different inputs. Expected, not a bug.
- If CAM2 is missing *and* the CAM3 / CAM4 frames have no capture time (camera clock sync failed), the coil time base is
  missing and the decision waits for the part window (500 ms); a coil delay shorter than that fires late (logged as
  DEADLINE MISSED). Unchanged; normally the capture time is there.

---

## 2026-12-03 <a id="2026-12-03-6"></a>

### Change: one model file - `maskrcnn_oring_combined_op15.onnx` removed

`Services/MaskRCNNDetector.cs`, `Services/InspectionService.cs` (comment), `RoboViz.csproj`, `.gitignore`

- *Was:* start-up required `Assets\maskrcnn_oring_combined.onnx` to exist, but `MaskRCNNDetector.ResolveModelPath` then
  loaded `maskrcnn_oring_combined_op15.onnx` whenever that file existed (also after a fall-back to the CPU). The `_op15`
  copy was made by `tools/convert_maskrcnn_opset15.py` for the first models, exported at opset 17, whose RoiAlign
  cannot run on ONNX Runtime's GPU provider. Since v3 the trainer exports opset 15 directly, so both names held the same
  file. The flaw: a new model copied over only `maskrcnn_oring_combined.onnx` - the name start-up checks - was never
  used, with no warning; and every build folder carried the model twice (2 x 168 MB).
- *Now:* RoboViz loads exactly `Assets\maskrcnn_oring_combined.onnx`. The `_op15` file is deleted from the repository
  and no longer copied by the build. A leftover `_op15` file (for example in an old `bin` folder) is ignored and only
  named in `gpu_init.log`. To deploy a model, copy it over `maskrcnn_oring_combined.onnx`; it must be opset 15 or lower
  (the trainer's export is; `test_onnx_export.py` checks it).
- Speed unchanged: the deployed v9 file is opset 15, so RoiAlign stays on the GPU.

---

## 2026-12-03 <a id="2026-12-03-5"></a>

### Repository: `camera_slots.json` is in git

- `RoboViz/Assets/camera_slots.json` is no longer ignored (entry 2026-12-03-3 had made it per-PC). It holds the line's
  settings: which camera is in which slot, trigger group, the in-camera trigger delay of each camera (CAM1 580 ms,
  CAM2 870 ms, CAM3 / CAM4 890 ms) and exposure / gain / gamma. Without it a fresh clone started with no camera assigned,
  trigger delays 0 and no exposure settings until the camera setup dialog was confirmed.
- Committed content: the line's file of 2026-12-01 (from the dev PC's `bin\Debug` copy, identical to `bin\Release`). It
  has no camera serial numbers yet (`DeviceSerial`), so the cameras are matched by enumeration position until Start Stream
  -> Start is confirmed once; that saves the serials (and fills in the exposure of CAM2 / CAM4) into the file.
- The file changes on the line when the camera setup is confirmed. Commit it from the line PC after such a change, so
  git keeps the line's current settings. `ui_state.json` (selected model) stays ignored.

---

## 2026-12-03 <a id="2026-12-03-4"></a>

### Model: Mask R-CNN v9 replaces v8

`RoboViz/Assets/maskrcnn_oring_combined.onnx` and `maskrcnn_oring_combined_op15.onnx` (the same file, Git LFS)

- v9 is v8's pipeline and settings, trained on v8's data plus 452 newly labelled side views of the 2026-12-01 session
  (Model 1 CAM3 60 / CAM4 66, Model 2 CAM3 153 / CAM4 173): 2116 images, 1247 with defect masks, 869 good. v8's
  train / validation split was kept, so both models are compared on images neither was trained on. Training run (dev PC):
  `F:\standard elastomers\yolo_training\maskrcnn\dataset\runs_gui\20261203_144246_se_data_v9`, best epoch 36.
  sha256 `9f5a0452e2e696aa399fe81a8ec387c252ec5567197bbc50a82e2f3d6d83ce27`.
- Validation images, threshold 0.5, `MinDefectAreaPx` 80:

  | | v9 | v8 |
  |---|---|---|
  | defect images found | 224 of 238 | 208 of 238 |
  | – side views (CAM3/CAM4) | 143 of 149 | 128 of 149 |
  | – top views (CAM1/CAM2) | 81 of 89 | 80 of 89 |
  | good images flagged | 27 of 191 | 23 of 191 |

  With the threshold set so both give the same number of false alarms, v9 finds more side-view defects (v9 at 0.6:
  142 found, 11 of 85 good side views flagged; v8 at 0.5: 128 found, 12 flagged). Top views: equal.
- Not measured: false alarms on good parts of the 2026-12-01 session (current camera settings). No good images of that
  session exist yet.
- Verification: ONNX export check all PASS (contract, opset 15, CUDA, 0 of 80 verdicts differ from PyTorch).
  RoboViz.Bench (this repository's C# pipeline, with v9) against the Python evaluation on 1044 images of
  `E:\StandardElastomersData`: 1034 verdicts agree. The 10 differences are good CAM3/CAM4 images scoring 0.42-0.58
  (RoboViz's 4x4 bin rounds down), 5 in each direction.
- v8 (md5 `8729292e...`) is in commit 37c2072 and, on the dev PC, in
  `E:\inspection-feature-hardware-trigger_backups\RoboViz\Assets\backup_2026-12-03_before_v9`.

---

## 2026-12-03 <a id="2026-12-03-3"></a>

### Repository: models in Git LFS, per-PC files ignored, backups moved out

- The models RoboViz loads are now in git, stored with Git LFS (`.gitattributes`): `maskrcnn_oring_combined.onnx` and
  `maskrcnn_oring_combined_op15.onnx` (both the v8 Mask R-CNN, one 168 MB LFS object) and `yolo11n_seg_contour.onnx`.
  Before, all `*.onnx` were ignored, so a pull never updated the model on the line PC. A PC without Git LFS gets small
  text pointer files instead and RoboViz cannot load the model: check `git lfs version` first (Git for Windows includes it).
- Ignored now: `RoboViz/Assets/camera_slots.json` and `ui_state.json` (written by RoboViz on each PC: that line's camera
  serials and settings, the selected model), the `*.bak` / `*.moved` / `*.tmp` files of the settings take-over, and every
  `bin/` and `obj/` folder (RoboViz.Bench too).
- Backups of older models, thresholds and Release configs (`RoboViz/Assets/backup_*`, `maskrcnn_oring_combined_old.onnx`,
  1.2 GB) moved out of the repository; on the dev PC they are in `E:\inspection-feature-hardware-trigger_backups`.
- Added: RoboViz.Bench (offline benchmark; not in `RoboViz.slnx`, so it is not built with RoboViz) and
  `tools/convert_maskrcnn_opset15.py`.

---

## 2026-12-03 <a id="2026-12-03-2"></a>

### Change: settings files are read from `RoboViz\Assets` next to the solution, not from `bin`

`Models/ConfigPaths.cs` (new), `Models/TriggerModels.cs`, `Models/CameraSlotConfig.cs`, `Models/UiState.cs`,
`Views/MainWindow.xaml.cs`, `RoboViz.csproj`

- *Was:* `trigger_config.json`, `camera_slots.json` and `ui_state.json` were read from `Assets` next to the exe. `bin\Debug`
  and `bin\Release` (and RoboViz.Bench) each had their own copies. `trigger_config.json` was copied there by the build
  (PreserveNewest), so an edit to `RoboViz\Assets\trigger_config.json` did not reach a bin copy that was newer, and an edit
  to a bin copy did not reach the other build. `camera_slots.json` existed only in `bin`.
- *Now:* RoboViz looks for `RoboViz.slnx` in the folders above the exe and uses `<solution folder>\RoboViz\Assets` for these
  three files (for example `E:\inspection-feature-hardware-trigger\RoboViz\Assets`). Debug, Release and Bench share them; a
  rebuild or clean does not touch them; moving the whole tree to another drive keeps working. Without a `RoboViz.slnx`
  above the exe, `Assets` next to the exe is used as before. Models, threshold CSVs and `background.bmp` are still loaded
  from `Assets` next to the exe.
- *Taking over old copies:* at the first use of each file, a copy left in `bin\...\Assets` is taken over: copied if the
  solution folder has none; if both differ, the newer one is kept (the replaced file is saved as `<name>.<time>.bak`); the
  bin copy is then renamed to `<name>.moved`. No content is deleted. Each step is written to `camera_startup.log`.
- `trigger_config.json` is no longer copied to `bin`. Because a file that stops being a build output is deleted by the next
  build's IncrementalClean, two build targets keep an existing bin copy (so a copy edited by hand on the line reaches
  the take-over instead of being deleted).
- `camera_slots.json` and `ui_state.json` in `RoboViz\Assets` are not tracked by git; they hold this line's camera serials
  and the selected model.

**Verification (2026-12-03, dev PC):** Debug, Release and Bench Release build with 0 warnings / 0 errors. Test exe in a
copy of the tree: settings folder found from `RoboViz.slnx`; old bin copies taken over (missing -> copied; newer and
different -> copied over with `.bak`; older and different -> not used; same -> renamed only); second start takes over
nothing; outside a tree it falls back to `Assets` next to the exe. Build test: a bin `trigger_config.json` listed as an
earlier build output is deleted by IncrementalClean and restored by the target with the same content and time.

---

## 2026-12-03 <a id="2026-12-03-1"></a>

### Fix: model selection, model-mismatch REWORK, camera assignment and camera exposure across restarts

Reported on the line: CAM1/CAM2 REWORK with "Inner Radius" failing on almost every part; after some restarts the
cameras ran with default exposure; the camera assignment made in *Start Stream* was not kept.

**1. Model selection is remembered** (`Models/UiState.cs` new, `Views/MainWindow.xaml.cs`)
- *Was:* RoboViz always started on Model 2 (`BtnModel2 IsChecked="True"`, service created with `"Model 2"`). Model 1 parts
  are then judged with Model 2 limits: on all good Model 1 images in `E:\StandardElastomersData` that is REWORK
  "Inner Radius" on 100 % of CAM1 and CAM2 images (Model 1 hole ~350 / 335 px vs Model 2 limits 396 / 380 px).
- *Now:* the MODEL buttons save the choice to `Assets/ui_state.json` (app-written, not copied by the build); start-up
  uses it (default Model 2 if missing/unreadable). The buttons are set without running a second switch.

**2. Wrong model button gives a warning instead of REWORK** (`Services/ThresholdConfig.cs`, `Services/InspectionService.cs`,
`Models/InspectionResult.cs`, `Views/MainWindow.xaml.cs`)
- Both models' limits and typical ring sizes (`mean` column of the stats CSVs) are loaded, as one immutable object
  (a model switch can no longer mix the two models' CAM1/CAM2 limits mid-inspection).
- A ring whose **inner radius** lies within half the gap between the two models' typical inner radii of the *other*
  model's value is the other model: it is judged with **that** model's limits, `InspectionResult.ModelMismatch` /
  `JudgedWithModel` are set, the tile shows `MODEL? ring = Model 1 (Model 2 selected)`, the status line shows a
  warning until the model is switched or a matching part arrives, and the metrics table shows the limits used.
  Logged to `gpu_init.log` at most once a minute.
- Outer radius is deliberately not used: it overlaps between the models on CAM1 (12-01 Model 2 parts 676-685 px,
  Model 1 up to 692 px, cut rings up to 713 px). The hole separates them cleanly (Model 1 <= 361 / 346 px,
  Model 2 >= 397 / 379 px on CAM1 / CAM2; band edges ~381 / ~365 px).
- *Residual risk:* a part of the selected model whose hole is ~30 px (half the gap) off its typical size would be
  judged with the other model's limits (and flagged). No such part exists in the data.

**3. Model 2 CAM2 inner-radius limit 4 px lower** (`Assets/model2_3002_measurements_stats.csv`, p5 380.42 -> 376.42):
the 12-01 session sits ~2 px lower than 11-27; 2 parts were 0.2-0.5 px under the old limit. Old file:
`backup_2026-12-03_m2cam2_inner/`; notes in `backup_2026-11-29_thresholds/README.txt` (both kept outside the repository,
dev PC: `E:\inspection-feature-hardware-trigger_backups\RoboViz\Assets`).

**4. Camera assignment kept by serial number** (`Models/CameraSlotConfig.cs`, `Services/CameraManager.cs`, `Views/MainWindow.xaml.cs`)
- *Was:* each slot stored only `DeviceIndex`, the camera's position in the SDK's enumeration, which is not guaranteed
  to be the same in every run. A changed order put a camera in the wrong slot - with that slot's trigger delay and
  exposure - and left the right camera on its power-up defaults. If no camera was found at start-up (cameras still
  booting), every slot was reset and *Start Stream* showed no assignment.
- *Now:* confirming the *Start Stream* dialog saves each slot's camera serial (`DeviceSerial`). At start-up and before
  the dialog, slots are re-mapped from the serials; a missing camera's slot is not armed and is named in the details
  panel. Start-up waits up to 45 s (every 3 s) for the saved cameras to appear. Files without serials keep working
  by position, with a note to confirm *Start Stream* once.

**5. Exposure / gain of every camera in camera_slots.json** (`Services/CameraManager.cs`, `Views/MainWindow.xaml.cs`)
- *Verified:* settings in `camera_slots.json` ARE written at every start (`StartTriggerMode` -> `StartHardwareTrigger` ->
  `ApplyCameraSettings`) and nothing overwrites them later. But the file only had settings for CAM1 (full) and
  CAM3 (no exposure); CAM2, CAM4 and CAM3's exposure were never set by RoboViz and ran on whatever the camera
  powered up with.
- *Now:* after arming, each camera's values are read back. When the *Start Stream* dialog is confirmed, every setting
  the file does not have yet is filled in from the camera and saved (values already in the file are never changed);
  the saved values are listed in the details panel to check. Each start shows what every camera runs with and whether
  it came from the file.
- New `camera_startup.log` (appended across restarts, unlike `gpu_init.log`): enumerated cameras, slot mapping, settings
  written and read back.

**Verification (2026-12-03, dev PC, no cameras):** Debug, Release and Bench Release build with 0 warnings / 0 errors.
`InspectionService` run on 1528 CAM1/CAM2 images (E:\StandardElastomersData + G:\se_data 12-01) with each model
selected: correct model -> 0 mismatch flags, 0 inner-radius fails; wrong model -> 1459 of 1459 measured rings flagged,
and 0 of 1528 images change verdict with the button. `ui_state.json` and `camera_slots.json` round trips checked.
**Not tested on camera hardware** (serial mapping, 45 s wait, read-back, saving settings): check on the line with
`camera_startup.log`.

---

## 2026-07-24 <a id="2026-07-24-2"></a>

### Mitigation (interim, not a fix): disabled the Stop Trigger button (Finding #2)

**Files changed:** `RoboViz/Views/MainWindow.xaml` (commented out the `BtnTriggerStop` button), `RoboViz/Views/MainWindow.xaml.cs` (commented out the three `BtnTriggerStop.IsEnabled = ...` references that would otherwise fail to compile once the XAML element is gone)

**What this is:** finding #2 (`TriggerService.Stop()` doesn't wait for its producer/consumer threads before `Dispose()` tears down their queues, which can crash the app if a sensor fires at the wrong instant) has **not** been fixed. This change only removes one of its three exposure paths — the dedicated "Stop Trigger" button — as a stop-gap while the real fix is scheduled.

**Why this alone isn't enough:** two of the three paths that call `TriggerService.Stop()` → `Dispose()` are still live:
- **"Stop Stream" button** (`BtnStream` / `Stream_Click`) — untouched. Clicking it while trigger mode is running still hits the exact same unsafe sequence.
- **Closing the app window** (`OnClosed`) — untouched, and can't be removed the same way (the app has to be closable).

Only the standalone "Stop Trigger" button (`TriggerStop_Click`) is now unreachable from the UI.

**What was intentionally preserved:** `TriggerStop_Click` itself was left in code-behind (commented explaining why), not deleted — restoring the button is a one-line XAML uncomment away if this interim approach needs to be reverted. `BtnTriggerStart`'s own enable/disable logic was left as-is.

**Operational consequence:** there is now no UI control to stop trigger processing without either stopping the whole camera stream (`Stop Stream`, which still carries the same race) or closing the application entirely. If trigger mode ever needs to be paused independently (e.g. for maintenance) without touching the stream or closing the app, that capability is currently gone.

**Recommended follow-up:** implement the actual fix discussed in the review session — change `TriggerService.Stop()` to synchronously `Thread.Join()` its producer/consumer threads (instead of the current fire-and-forget `Task.Run`) before `Dispose()` disposes their queues. That fix closes the race on all three paths at once (including the two still open above) and would make re-enabling the Stop Trigger button safe again.

---

## 2026-07-24 <a id="2026-07-24-1"></a>

### Fix: CAM3/CAM4 stale-frame risk (Findings #1)

**Files changed:** `RoboViz/Services/TriggerService.cs` (STAGE 3 capture loop inside `ProcessTriggerCore`)

**What was wrong:** For Trigger Group 2 (CAM2 sentinel + CAM3/CAM4 non-sentinel), the non-sentinel cameras' frames were fetched with `GetLatestFrame()`, which has no concept of "is this actually the new frame from this trigger" — it just returns whatever's currently in the buffer. The only thing standing between that and a stale (previous-cycle) frame was `CaptureDelayMs`, a fixed-duration sleep meant to give each camera's independent capture pipeline time to finish before being asked. That value was also found to be silently forced to `0` by the Camera Setup dialog (`CameraSetupDialog.xaml.cs:120`) every time it's used, removing what little protection existed. Net effect: CAM3/CAM4 could be scored against the wrong physical part with no error or log entry indicating it happened.

**Why a numeric fix (just un-hardcoding `CaptureDelayMs`) wasn't enough:** even a correctly-tuned delay is a guess based on typical timing — it doesn't hold up if a camera is occasionally slower than usual (network hiccup, USB contention, CPU busy running inference for another camera at that exact moment). A fixed sleep can never *prove* the frame is fresh, only make it statistically likely.

**What was actually changed:** `CameraManager` already tracks a per-camera frame sequence counter (incremented by each camera's grab thread every time a new frame lands) and already exposes it via `GetFrameSequence()` / `GetLatestFrameWithSequence()` — this is the same mechanism the sentinel camera implicitly relies on for its own guarantee of freshness. STAGE 3 was changed to use it explicitly, for every camera in the group:

1. Before any camera-specific wait, snapshot each camera's current sequence number as a baseline.
2. Keep the existing `CaptureDelayMs` sleep as a head start (unchanged — still a reasonable pacing hint), but no longer rely on it for correctness.
3. In the retry loop (same budget as before: up to 10 attempts, 200ms apart), only accept a frame once its sequence number is strictly greater than the baseline — i.e. it's provably a frame that arrived *after* this trigger fired, not a leftover.
4. If nothing newer arrives within the retry budget, fall back to whatever's latest anyway (so the pipeline never stalls or drops a cycle) — but this path now logs a clear `WARNING` line naming the camera, instead of silently proceeding as before.

**Why this was chosen over just fixing the dialog's hardcoded `0`:** this fix makes the correctness guarantee independent of `CaptureDelayMs`'s value entirely. Even with the dialog's bug left exactly as-is (`CaptureDelayMs` still forced to `0`), CAM3/CAM4 can no longer be silently served a stale frame — the sequence check catches it regardless. The dialog hardcoding `0` is still worth fixing separately (it removes a useful head-start optimization and there's still no UI to tune it), but it's no longer a correctness risk, only a minor performance one (more retry cycles spent waiting before the sequence check passes). That follow-up was intentionally deferred rather than bundled into this change.

**Verification:** `dotnet build` succeeds with 0 errors (2 pre-existing, unrelated nullable-reference warnings at `TriggerService.cs:99` and `:106`, not touched by this change). Not yet verified against live hardware — recommend confirming on the actual line before relying on it in production, specifically watching `gpu_init.log`/debug output for `STAGE 3 ... WARNING — no confirmed-fresh frame` lines, which would indicate a camera is regularly missing its `CaptureDelayMs` window (worth then also fixing the dialog and/or lengthening that camera's delay).

**Related, not yet fixed:** `docs/bug-review-findings.md` findings #2 (`Stop()`/`Dispose()` race) through #9 remain open. #2 was discussed in detail in the same review session (fix: make `Stop()` synchronously `Thread.Join()` its producer/consumer threads instead of a fire-and-forget `Task.Run`, so `Dispose()` can't tear down the queues out from under a still-running thread) but was not yet implemented as of this entry.

---

*Add new entries above this line, newest first, dated `YYYY-MM-DD`. Give each entry a stable anchor (`<a id="YYYY-MM-DD-N"></a>`) so `bug-review-findings.md` can link directly to it.*
