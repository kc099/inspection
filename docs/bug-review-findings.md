# RoboViz — Bug Review Findings

**Date:** 2026-07-24
**Branch reviewed:** `migration/modbus-to-http`
**Scope:** Manual code review of the trigger pipeline, camera setup dialog, and GPU/model init code (`RoboViz/Services/`, `RoboViz/Views/`). Not a tool-driven static analysis pass — findings come from direct reading and tracing of call sites.
**Status:** Reported for review. Nothing in this document has been fixed yet — see the Status column.

Findings are ranked most severe first. `CONFIRMED` means the mechanism was verified directly against the code. `PLAUSIBLE` means the code-level issue is real but confirming actual impact needs information outside this repo (e.g. the Python tuning pipeline, or the YOLO model's training labels).

| # | Status | Verdict | Area |
|---|---|---|---|
| 1 | **Fixed 2026-07-24** | CONFIRMED | Stale frame risk |
| 2 | **Partially mitigated 2026-07-24** | CONFIRMED | Race condition / crash |
| 3 | Open | CONFIRMED | Misleading UI state |
| 4 | Open | CONFIRMED | Logging bug |
| 5 | Open | CONFIRMED | Misleading diagnostics |
| 6 | Open | PLAUSIBLE | Algorithm mismatch |
| 7 | Open | CONFIRMED | UI blocking |
| 8 | Open | CONFIRMED | Missing validation (latent) |
| 9 | Open | PLAUSIBLE | Missing filter |

---

## 1. Camera Setup dialog always saves `CaptureDelayMs = 0`

**File:** `RoboViz/Views/CameraSetupDialog.xaml.cs:120`
**Verdict:** CONFIRMED
**Status:** **Fixed 2026-07-24** — see [`docs/fix-log.md`](fix-log.md#2026-07-24-1)

`CollectConfigs()` hardcodes `CaptureDelayMs = 0` for every camera slot whenever a user confirms the Camera Setup dialog, permanently overwriting the tuned 50ms default and persisting `0` to `camera_slots.json` for all future launches. The dialog has no UI field for this value at all — its "delay" textbox instead writes `TriggerDelayUs` (a different, in-camera setting).

**Failure scenario:** `TriggerService.ProcessTriggerCore` (`TriggerService.cs:374-404`) uses `CaptureDelayMs` to decide how long to wait after a trigger before calling `GetLatestFrame()` for each non-sentinel camera in a group. With it at 0, that wait is skipped. Unlike the sentinel camera (which uses `WaitForNewFrame` and is guaranteed a fresh frame), `GetLatestFrame()` has no freshness check — for Trigger Group 2 (CAM2 sentinel + CAM3/CAM4 non-sentinel), CAM3 or CAM4 can be inspected using the previous cycle's leftover frame if the new hardware-triggered frame hasn't landed yet, with no error raised: **the system silently scores the wrong physical part.**

**Fix applied:** Rather than patching the dialog's hardcoded `0` (a numeric band-aid that would still just be a guess), `TriggerService.ProcessTriggerCore`'s STAGE 3 capture loop was changed to verify frame freshness directly, for every camera in a group — not just the sentinel — using `CameraManager`'s frame sequence counter (`GetFrameSequence` / `GetLatestFrameWithSequence`). Each camera's sequence number is snapshotted before the wait; the retry loop (same 10×200ms budget as before) now only accepts a frame once its sequence number has actually advanced past that baseline, confirming it's genuinely this cycle's frame rather than a leftover. If nothing newer shows up within the retry budget, it still falls back to the latest available frame (never blocks the pipeline) but now logs a clear `WARNING` instead of silently proceeding. This makes the fix independent of `CaptureDelayMs`'s value — the dialog's `0` no longer creates real risk, though fixing the dialog itself remains worth doing separately for clarity/tunability. Full detail in the fix log entry linked above.

---

## 2. `Stop()` then `Dispose()` can crash the app

**File:** `RoboViz/Services/TriggerService.cs:152`
**Verdict:** CONFIRMED
**Status:** **Partially mitigated 2026-07-24** — see [`docs/fix-log.md`](fix-log.md#2026-07-24-2). The underlying race is **not fixed**; the dedicated "Stop Trigger" button was disabled as an interim measure to remove one of its three exposure paths. "Stop Stream" and closing the app window still carry the same risk.

`TriggerService.Stop()` joins its producer/consumer threads asynchronously via a fire-and-forget `Task.Run` (not awaited), but every caller — `Stream_Click` (`MainWindow.xaml.cs:689-690`), `TriggerStop_Click` (`:1138-1139`), and `OnClosed` (`:1055`, via `Dispose()` which calls `Stop()` internally) — disposes the underlying `BlockingCollection` queues immediately after, without waiting for those threads to actually exit.

**Failure scenario:** If a sensor fires at that instant, the producer thread (`SentinelWaiterLoop`) can wake from its blocking `WaitForNewFrame()` and call `queue.Add(...)` after the queue has already been disposed. `BlockingCollection.Add()` on a disposed collection throws `ObjectDisposedException`, which is **not** caught by the existing `catch (InvalidOperationException)` in `TriggerService.cs:252-255`. The exception propagates to `AppDomain.CurrentDomain.UnhandledException` (`App.xaml.cs:34-41`), which shows a "Fatal Exception" message box and then terminates the whole process — right as an operator clicks Stop Stream/Trigger Stop or closes the window.

---

## 3. `"Running [HW TRIGGER]"` shown even with no camera armed

**File:** `RoboViz/Views/MainWindow.xaml.cs:398`
**Verdict:** CONFIRMED

In `StartTriggerMode()`, `_cameraManager.StartHardwareTrigger(...)` only runs when `anyCameraAssigned` is true, but the code unconditionally proceeds to start `TriggerService` and set `TriggerStatusText` to `"Running [HW TRIGGER] — ... waiting for camera-triggered frames..."` in green, regardless of whether arming actually happened.

**Failure scenario:** Zero cameras found during enumeration (SDK not installed, cameras unplugged/unpowered) → every slot's `DeviceIndex` resets to `-1` → `anyCameraAssigned` is false → cameras never arm, but the operator sees a green "Running" status implying the system is watching for parts when it is fully idle. This matches the "camera stream did not start" symptom reported earlier in the review conversation.

---

## 4. `gpu_init.log` wipes out the YOLO model's own diagnostics

**File:** `RoboViz/Services/MaskRCNNDetector.cs:46`
**Verdict:** CONFIRMED

`MaskRCNNDetector`'s constructor does `File.WriteAllText(DiagLogPath, ...)` — a fresh overwrite, not an append — to start a "clean" diagnostic log each run.

**Failure scenario:** In `Window_Loaded` (`MainWindow.xaml.cs:130-168`), the YOLO contour model loads first and writes its own line via `MaskRCNNDetector.LogDiag(...)`; `InspectionService` (and therefore `MaskRCNNDetector`'s constructor) is created afterward. Its `WriteAllText` truncates the whole file, so the YOLO load line is erased seconds after being written. Anyone troubleshooting a startup issue via `gpu_init.log` — as the project's own docs recommend — never sees the YOLO contour model's load status.

---

## 5. Hardcoded, misleading CUDA/cuDNN version-mismatch text in the log

**File:** `RoboViz/Services/MaskRCNNDetector.cs:262`
**Verdict:** CONFIRMED

When critical CUDA/cuDNN DLLs fail to load, `ProbeNativeLibraries()` logs a fixed diagnosis: *"Your cuDNN subfolder '12.9' requires CUDA 12.9+, but you have CUDA 12.6."* — a specific claim baked in from what looks like one past debugging session, not derived from the versions actually detected on the running machine.

**Failure scenario:** On any deployment machine with a different CUDA/cuDNN combination (or none at all), this line still prints verbatim, actively misdirecting whoever reads `gpu_init.log` to fix a GPU fallback issue. The real detected versions are logged separately in `CheckVersionCompatibility()`, so this text isn't just uninformative — it's actively wrong for most machines.

---

## 6. Live geometry uses `MinEnclosingCircle`, not the documented least-squares fit

**File:** `RoboViz/Services/OringMeasurement.cs:100`
**Verdict:** PLAUSIBLE — needs verifying against the Python tuning pipeline

`README.md` and `ARCHITECTURE.md` describe outer/inner ring measurement as a "least-squares circle fit," and `OringMeasurement.cs` still contains a full `FitCircleLsq()` implementation (lines 423-481) described as a direct port of the Python reference's `fit_circle_lsq()`. Neither `Measure()` nor `MeasureCam2()` calls it, though — both use `Cv2.MinEnclosingCircle()` instead. `FitCircleLsq` is dead code.

**Failure scenario:** `MinEnclosingCircle` fits the smallest circle containing every contour point, so a single noisy or protruding edge pixel can inflate the measured radius far more than a least-squares fit would. If the shipped threshold JSON/CSV files were tuned assuming least-squares behavior (as the Python reference implies), the app may be measuring systematically different, less noise-robust radii than what the thresholds were calibrated against — a plausible source of spurious REWORK verdicts on rings with one rough edge point. Not confirmable from this repo alone.

---

## 7. First manual Analyze can freeze the UI opening the Modbus port

**File:** `RoboViz/Views/MainWindow.xaml.cs:868`
**Verdict:** CONFIRMED

`StartTriggerMode()` explicitly wraps `EnsureOutputService()` in `Task.Run(...)` "to avoid UI blocking," since it can open a serial port under Modbus mode. `UpdateAnalysisResults()` calls `EnsureOutputService()` directly on the UI thread with no such protection.

**Failure scenario:** `CommunicationMode` is `"modbus"` and `_outputService` is still null (e.g. trigger mode was never started) → the first manual "Analyze" click opens the serial port synchronously on the UI thread → if the configured COM port is missing, busy, or slow to respond, the whole window freezes for the duration of that I/O instead of showing a responsive error.

---

## 8. No size check before filling the Mask R-CNN input buffer

**File:** `RoboViz/Services/MaskRCNNDetector.cs:543`
**Verdict:** CONFIRMED (latent — not currently triggered by any live call site)

`Detect()`/`FillInputBuffer()` index into a `ThreadLocal<float[]>` buffer sized exactly for 512×384 (`BufferLength = 1*3*InputHeight*InputWidth`), but compute offsets from the passed `Bitmap`'s actual `Width`/`Height` rather than the fixed `InputWidth`/`InputHeight` constants, with no assertion that they match.

**Failure scenario:** Every current call site resizes to exactly 512×384 first (`InspectionService.ResizeTo512x384`), so this is dormant today. But if a future caller — or a bug in the resize step — ever passes a differently-sized bitmap (e.g. a leftover 720×720 path from the pre-"combined model" design), `FillInputBuffer` writes past the end of the fixed-size buffer instead of failing with a clear error.

---

## 9. No class filtering when picking outer/inner ring contours

**File:** `RoboViz/Services/YoloContourDetector.cs:160`
**Verdict:** PLAUSIBLE — needs verifying against the model's training labels

`DetectContours()` picks the highest-scoring class per detection but never restricts which class IDs count as valid ring-boundary detections, and `OringMeasurement.MeasureCam2()` (`OringMeasurement.cs:183-191`) simply sorts all returned contours by area and takes the top 2 as outer/inner ring, with no class check.

**Failure scenario:** If the model ever fires a spurious or wrong-class detection (out of its 4 classes) whose contour area is larger than the true inner ring's, it would be silently substituted into the geometry calculation and reported as if it were the ring boundary. Not confirmable from this repo alone — the model's class-label semantics aren't visible here.

---

*This document is a snapshot from the review conversation on 2026-07-24. Update the Status column (Open / In Progress / Fixed / Won't Fix / Deferred) as items are triaged and addressed, rather than deleting rows — it's useful history for why a given behavior looks the way it does.*
