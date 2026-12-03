# RoboViz — Architecture & Onboarding Report

*A plain-English-to-expert walkthrough of how the application is built, what AI models it runs, how work is split across threads, how it talks to cameras and the PLC, and what a new engineer should do first.*

| | |
|---|---|
| **Repository** | `inspection-feature-hardware-trigger` |
| **Branch** | `migration/modbus-to-http` |
| **Platform** | .NET 10 · WPF · Windows x64 |
| **Report date** | 2026-07-24 |

An HTML version of this same report, with styled diagrams and a sidebar, lives alongside it at [`docs/architecture-report.html`](architecture-report.html) (open it in a browser with an internet connection so the diagrams render).

## Contents

1. [What this system is](#1-what-this-system-is)
2. [Technology stack](#2-technology-stack)
3. [AI & computer-vision models](#3-ai--computer-vision-models)
4. [Component architecture](#4-component-architecture)
5. [Startup sequence](#5-startup-sequence)
6. [Runtime pipeline — sensor fire to output signal](#6-runtime-pipeline--sensor-fire-to-output-signal)
7. [Per-camera verdict logic](#7-per-camera-verdict-logic-inside-stage-4)
8. [Output decision logic](#8-output-decision-logic)
9. [Threads & concurrency](#9-threads--concurrency)
10. [Communication channels](#10-communication-channels)
11. [Configuration files](#11-configuration-files)
12. [Where docs and code disagree](#12-where-the-existing-docs-and-the-code-disagree)
13. [New developer checklist](#13-new-developer-checklist)
14. [Glossary](#14-glossary)

---

## 1. What this system is

RoboViz is a Windows desktop application that stands next to a conveyor belt, watches rubber O-rings (and washers) go past on cameras, decides in real time whether each part is good, and tells a machine to physically kick out the bad ones.

**In plain terms:** a sensor on the conveyor detects a part arriving and fires a signal. That signal directly triggers up to four industrial cameras to take a picture at the instant the part is in view. The software measures the part's shape and runs it through an AI model trained to spot surface defects. Based on the result — **PASS**, **REWORK**, or **REJECT** — it sends a signal to a controller (a PLC or a small networked control board) that operates an air-jet or gate to remove the part from the line.

The project is mid-migration: it used to send that outbound signal only over **Modbus RTU** (a serial protocol common on factory floors), and is being moved to also support plain **HTTP** calls to a small networked controller. Both paths exist side by side today, selected by one config value — see [§10](#10-communication-channels).

> **Two physical lines, one app.** The system is wired for two independent conveyors sharing one process: `Trigger Group 1` is a single camera (CAM 1) on one conveyor; `Trigger Group 2` is three cameras (CAM 2, 3, 4) on a second conveyor. Each group has its own sensor, its own capture pipeline, and its own output signal — they run fully in parallel and never block each other.

---

## 2. Technology stack

| Layer | Technology | Why |
|---|---|---|
| UI shell | WPF, .NET 10, C# 14 | Native Windows desktop app; direct access to serial ports, GPU, and the camera vendor SDK. |
| ML inference | Microsoft.ML.OnnxRuntime.Gpu 1.24.2 | Runs pre-trained models exported to the ONNX format, with NVIDIA CUDA acceleration and automatic CPU fallback. |
| Classical vision | OpenCvSharp4 4.10 | Background subtraction, contour finding, least-squares circle fitting — no AI involved for basic geometry. |
| GPU acceleration | NVIDIA CUDA 12.x + cuDNN 9 | Cuts Mask R-CNN inference from ~1–2s (CPU) to a few hundred ms. |
| Camera SDK | MvCameraControl.Net.Standard 4.4.1 (HikRobot MVS) | Vendor SDK for GigE / USB machine-vision cameras, including hardware trigger control. |
| Legacy PLC link | NModbus 3.0.81 + NModbus.Serial | Modbus RTU master over RS-485 serial — the original, still-supported output path. |
| New PLC link | System.Net.Http (built-in) | Plain HTTP POST to a networked controller — the path this branch is migrating toward. |
| Serial transport | System.IO.Ports 10.0.3 | Underlies the Modbus RTU connection. |

---

## 3. AI & computer-vision models

Three distinct techniques are combined. Two are learned models (ONNX files loaded at startup); one is classical, rule-based computer vision with no learned weights at all.

| Technique | File | Input | Used for | Runs on |
|---|---|---|---|---|
| **Mask R-CNN** (combined model) | `Assets/maskrcnn_oring_combined.onnx` | 512×384 RGB tensor | Defect / surface-anomaly detection — the final PASS/REJECT call, run for **every** camera (1–4). | GPU (CUDA), CPU fallback |
| **YOLO11n-seg** (contour model) | `Assets/yolo11n_seg_contour.onnx` | Full-res frame | Reconstructs the ring's inner/outer contours from a segmentation mask, feeding the classical circle-fit math. Always used for CAM 2; used for CAM 1 too when `Cam1GeoMethod` is `"yolo"`. | CPU (small, <1s load) |
| **Classical geometry** (no model) | `OringMeasurement.cs` | Full-res frame | Background subtraction → threshold → morphology → contour → least-squares circle fit. The original CAM 1 method; still available via `Cam1GeoMethod: "opencv"`. | CPU |

Both learned models are two-class (background vs. defect / ring). The Mask R-CNN model produces bounding boxes, confidence scores, and pixel masks; a detection above `score > 0.5` is enough to reject a part.

> **Not currently active.** The `Assets/` folder still ships **PatchCore** anomaly-detection models (`patchcore_model1/2_*.onnx`) and an older, non-combined Mask R-CNN model (`maskrcnn_oring.onnx`). These are leftovers from an earlier design — there is no `PatchCoreDetector.cs` in the codebase anymore, and nothing loads those files at runtime. See [§12](#12-where-the-existing-docs-and-the-code-disagree).

---

## 4. Component architecture

One process, six main services, talking to hardware on both ends: cameras upstream, a PLC/controller downstream.

```mermaid
flowchart TB
    subgraph EXT["External hardware"]
        SENSOR(["Opto sensor · 24V line"])
        CAMS(["HikRobot cameras 1-4 on conveyor"])
        PCB(["PLC / networked controller · 192.168.4.1"])
    end
    subgraph APPBOX["RoboViz.exe - WPF process, .NET 10"]
        UI["MainWindow<br/>MainWindow.xaml.cs"]
        CM["CameraManager<br/>CameraManager.cs"]
        TS["TriggerService<br/>TriggerService.cs"]
        IS["InspectionService<br/>InspectionService.cs"]
        OCS["OutputCommunicationService<br/>OutputCommunicationService.cs"]
        MBS["ModbusService<br/>ModbusService.cs"]
    end
    SENSOR -->|trigger pulse| CAMS
    CAMS <-->|MVS SDK, GigE/USB| CM
    CM -->|WaitForNewFrame / GetLatestFrame| TS
    UI --> CM
    UI --> TS
    UI --> IS
    TS --> IS
    TS --> OCS
    OCS -->|Modbus RTU| MBS
    MBS <-->|RS-485 serial| PCB
    OCS -->|HTTP POST /coil| PCB
```

*Fig. 1 — Component map. Sources: `MainWindow.xaml.cs` · `CameraManager.cs` · `TriggerService.cs` · `InspectionService.cs` · `OutputCommunicationService.cs` · `ModbusService.cs`*

`InspectionService` never talks to hardware directly — it only takes a bitmap in and hands a verdict back. That separation is what lets the same inspection code run whether the frame came from a live camera or a manually loaded test image (the "Analyze" button in the UI).

---

## 5. Startup sequence

Everything from process launch to "waiting for the next part" happens in `MainWindow.Window_Loaded`. Model loading runs off the UI thread so the window stays responsive during GPU warm-up.

```mermaid
flowchart TD
    START(["App launch"]) --> LOADYOLO["Load YOLO contour model on CPU"]
    LOADYOLO --> LOADBG["Load CAM2 background reference image"]
    LOADBG --> LOADMRCNN["Load combined Mask R-CNN model"]
    LOADMRCNN --> GPU{"CUDA + cuDNN init succeeds?"}
    GPU -- yes --> WARM["Run 3-pass GPU warm-up"]
    GPU -- no --> CPU["Fall back to CPU provider"]
    WARM --> READY["Model ready - Analyze button enabled"]
    CPU --> READY
    READY --> ENUM["Enumerate cameras"]
    ENUM --> SLOTS{"camera_slots.json exists?"}
    SLOTS -- yes --> APPLY["Apply saved slot to device mapping"]
    SLOTS -- no --> DEFAULT["Use default 1:1 mapping"]
    APPLY --> ARM["Arm cameras in hardware-trigger mode"]
    DEFAULT --> ARM
    ARM --> TRIG["Start TriggerService (producer + consumer per group)"]
    TRIG --> IDLE(["Idle - waiting for sensor"])
```

*Fig. 2 — Startup. Sources: `MainWindow.xaml.cs` (`Window_Loaded`, `StartTriggerMode`) · `CameraSlotConfig.cs` · `MaskRCNNDetector.cs`*

A 3-minute timeout guards the whole load — on a slow PCIe/CPU combination this can legitimately take a while the first time, because cuDNN searches for the fastest convolution algorithm and caches the result (see `gpu_init.log`).

---

## 6. Runtime pipeline — sensor fire to output signal

This is the core loop, and it is deliberately staged — the code itself logs `[Pipeline-G{group}] STAGE 1` through `STAGE 6`, which this diagram mirrors exactly so the flowchart and the debug log read the same way.

```mermaid
flowchart TD
    S0(["24V sensor fires on conveyor"]) --> S1
    subgraph STAGE1["STAGE 1 - Sentinel wait"]
        S1["Camera captures frame in hardware-trigger mode"] --> S1b["Camera's own grab thread signals frame arrival"]
        S1b --> S1c["Producer thread wakes from WaitForNewFrame(), enqueues TriggerEvent"]
    end
    S1c --> Q{"Queue still accepting events?"}
    Q -- shutting down --> STOP(["Discard - thread exits"])
    Q -- yes --> S2
    subgraph STAGE2["STAGE 2 - Dequeue"]
        S2["Consumer thread dequeues event"] --> S2b["Set READY_T(n) = 0 (busy)"]
    end
    S2b --> RDY{"Cameras streaming AND armed for hardware trigger?"}
    RDY -- no --> ABORT["Post empty result - 'Not ready' reason to UI"]
    RDY -- yes --> S3
    subgraph STAGE3["STAGE 3 - Frame capture"]
        S3["For each camera in this group, ordered by CaptureDelayMs"] --> S3b["Sleep until that camera's configured delay has elapsed"]
        S3b --> S3c["GetLatestFrame(), retry up to 10x / 200ms on miss"]
    end
    S3c --> S4
    subgraph STAGE4["STAGE 4 - Inference"]
        S4["Parallel.For across cameras - InspectionService.InspectMaskRCNN() runs concurrently on the ThreadPool"]
    end
    S4 --> S5
    subgraph STAGE5["STAGE 5 - Publish"]
        S5["Post results to UI thread via Dispatcher.BeginInvoke"] --> S5b["Fire-and-forget: WriteRejectionCoils()"]
    end
    S5b --> S6
    subgraph STAGE6["STAGE 6 - Recover"]
        S6["Set READY_T(n) = 1 (idle, ready for next part)"]
    end
    ABORT --> S6
    S6 --> S0b(["Back to waiting for sensor"])
```

*Fig. 3 — Hardware-trigger pipeline (per trigger group). Sources: `TriggerService.cs` (`SentinelWaiterLoop`, `ConsumerLoop`, `ProcessTrigger`, `ProcessTriggerCore`)*

Both trigger groups run this entire diagram independently and concurrently — Group 1's STAGE 4 inference does not wait for Group 2's, and vice versa. The `READY_T1` / `READY_T2` signal in STAGE 2 / STAGE 6 is what a PLC uses to know "don't send me another part yet, I'm still scoring the last one."

---

## 7. Per-camera verdict logic (inside STAGE 4)

Zooming into a single camera's `InspectMaskRCNN()` call: geometry is checked first and can short-circuit straight to a verdict before the GPU model ever runs.

```mermaid
flowchart TD
    F(["Captured frame"]) --> SKIP{"SkipGeoMeasurement for this camera slot?"}
    SKIP -- "yes (CAM 3, CAM 4)" --> RESIZE
    SKIP -- "no (CAM 1, CAM 2)" --> METHOD{"Which geometry method? (Cam1GeoMethod config for CAM1, always YOLO for CAM2)"}
    METHOD -- opencv --> GEOCV["Measure(): background-subtract + contour + least-squares circle fit"]
    METHOD -- yolo --> GEOYOLO["MeasureCam2(): YOLO11n-seg contour reconstruction"]
    GEOCV --> FOUND{"Ring contour(s) found?"}
    GEOYOLO --> FOUND
    FOUND -- no --> RJ1["REJECT (fail-safe - nothing slips through)"]
    FOUND -- yes --> CLIP{"Outer contour touches the frame edge?"}
    CLIP -- "yes: ring cut by the frame, not measurable - geometry skipped, Mask R-CNN decides" --> RESIZE
    CLIP -- no --> EVAL["Evaluate(): compare 6 metrics to the active model's thresholds"]
    EVAL --> REWORKQ{"Any 'rework' metric out of range?"}
    REWORKQ -- yes --> RW["REWORK - stop (shape issue, checked first)"]
    REWORKQ -- no --> REJECTQ{"Any 'reject' metric out of range?"}
    REJECTQ -- yes --> RJ3["REJECT - stop"]
    REJECTQ -- no --> RESIZE["Resize to 512x384"]
    RESIZE --> INFER["Mask R-CNN inference (GPU)"]
    INFER --> DEFECT{"Any detection with score > 0.5?"}
    DEFECT -- yes --> RJ4["REJECT - defect overlay drawn"]
    DEFECT -- no --> PASS["PASS"]
```

*Fig. 4 — Verdict decision tree. Sources: `InspectionService.cs` (`RunGeoEvaluation`, `InspectMaskRCNN`) · `ThresholdConfig.cs` · `OringMeasurement.cs`*

The six geometric metrics are outer/inner radius, outer/inner circularity, center distance, and eccentricity. Radius and circularity failures are classified as **REWORK** (shape is off but the part may be salvageable); center-distance and eccentricity failures are **REJECT** (structurally unsound). REWORK is checked first, so a part that fails both categories is reported as REWORK.

---

## 8. Output decision logic

Once all cameras in a trigger group have a verdict, `WriteRejectionCoils()` decides which single output signal (if any) to pulse. Group 2 has a configurable tie-break rule for when CAM 2 says REWORK but CAM 3/4 says REJECT at the same time.

```mermaid
flowchart TD
    V(["Verdicts collected for this batch"]) --> G{"Which trigger group?"}
    G -- "Group 1 (CAM1 only)" --> C1{"CAM1 verdict?"}
    C1 -- REWORK --> A1["Pulse Cam1_Rework coil"]
    C1 -- REJECT --> A2["Pulse Cam1_Reject coil"]
    C1 -- PASS --> N1(["No coil"])
    G -- "Group 2 (CAM2/3/4)" --> PRI{"ConflictPriority setting"}
    PRI -- "'reject' (default)" --> R1{"Any of CAM2/3/4 = REJECT?"}
    R1 -- yes --> A3["Pulse Cam234_Reject coil"]
    R1 -- no --> R2{"CAM2 = REWORK?"}
    R2 -- yes --> A4["Pulse Cam2_Rework coil"]
    R2 -- no --> N2(["No coil"])
    PRI -- "'rework'" --> W1{"CAM2 = REWORK?"}
    W1 -- yes --> A5["Pulse Cam2_Rework coil only (reject suppressed)"]
    W1 -- no --> W2{"Any of CAM2/3/4 = REJECT?"}
    W2 -- yes --> A6["Pulse Cam234_Reject coil"]
    W2 -- no --> N3(["No coil"])
```

*Fig. 5 — Output coil selection. Sources: `TriggerService.cs` (`WriteRejectionCoils`) · `TriggerModels.cs` (`OutputCoilConfig`)*

Every "pulse" is delay-then-hold-then-release: wait `xDelayMs`, write `true`, hold for `CoilOnDurationMs`, write `false`. The delay accounts for physical travel time between the camera and the reject mechanism further down the belt. The live config on this branch (`Assets/trigger_config.json`) has `ConflictPriority` set to `"rework"`.

---

## 9. Threads & concurrency

There is **no single fixed thread count** — it scales with how many cameras and trigger groups are configured. What's fixed is the *pattern*: one dedicated OS thread per camera, one producer and one consumer per trigger group, and everything else borrowed from the shared .NET ThreadPool.

> **Typical full deployment — 4 cameras, 2 trigger groups:** 1 UI thread + up to 4 camera grab threads + 2 sentinel producer threads + 2 consumer threads = **9 dedicated long-lived threads**, plus short-lived ThreadPool tasks and `Parallel.For` workers spun up per trigger event.

| Thread / task | Count | Created in | Lifetime | Does what |
|---|---|---|---|---|
| **UI thread** (WPF Dispatcher) | 1 | Process entry | Whole app run | All XAML rendering, button clicks, the 1s clock tick. Never touches cameras or hardware I/O directly — background work reports back to it via `Dispatcher.BeginInvoke`. |
| `CamGrab_{slot}` / `CamGrab_HW_{slot}` | 0–4 | `CameraManager.StartStreaming` / `StartHardwareTrigger` | Until `StopStreaming()` | One per active camera. Blocks on the vendor SDK's `GetImageBuffer()` call, writes the newest frame into a lock-protected slot, signals any thread waiting on it. |
| `TriggerProducer_G{n}` | 0–2 | `TriggerService.Start` | Until `Stop()` | One per active trigger group ("sentinel waiter"). Blocks on `WaitForNewFrame()` for that group's designated sentinel camera; when it wakes, enqueues a `TriggerEvent`. |
| `TriggerConsumer_G{n}` | 0–2 | `TriggerService.Start` | Until `Stop()` | One per active trigger group. Drains that group's event queue, runs the STAGE 2–6 pipeline (Fig. 3) end to end. |
| ThreadPool tasks (`Task.Run`) | ephemeral | Model loading, camera enumeration, READY-coil HTTP writes, reject-coil writes, manual Analyze | Milliseconds–seconds | Fire-and-forget work that must not block the UI or the consumer thread — e.g. an HTTP POST to the controller. |
| `Parallel.For` workers | ≤ cameras in group | `ProcessTriggerCore` (STAGE 4), `Analyze_Click` | One inference call | Run per-camera inference concurrently instead of one-after-another. Safe because `MaskRCNNDetector` uses a `ThreadLocal<float[]>` buffer and ONNX Runtime's `InferenceSession.Run` is thread-safe since v1.15. |
| OpenCV / CUDA internal threads | library-managed | `Cv2.SetNumThreads(4)` | Process lifetime | Not app threads, but worth knowing about: OpenCV and the CUDA execution provider each maintain their own internal worker pools, which can oversubscribe a CPU with fewer than ~12 cores when several inspections run in parallel. |

Frame handoff between threads never shares a live `Bitmap` — every read from `CameraManager` (`GetLatestFrame`, `WaitForNewFrame`) returns a fresh copy taken under a per-slot lock, so a grab thread overwriting the "latest frame" can never corrupt a copy another thread is still reading.

---

## 10. Communication channels

### Inbound: camera → app

HikRobot cameras connect over GigE or USB via the vendor's MVS SDK (`MvCameraControl.Net.Standard`). In hardware-trigger mode, each camera's opto-isolated input line (default `Line0`) is wired directly to the 24V sensor — the camera itself waits for the electrical pulse and captures the frame in hardware, with no software polling in the loop. The app's job is only to read whatever frame the camera already captured.

### Outbound: app → PLC / controller

`OutputCommunicationService` is a thin switch between two transports, chosen by one config field:

| | Modbus (legacy) | HTTP (this branch's target) |
|---|---|---|
| Config value | `CommunicationMode: "modbus"` | `CommunicationMode: "http"` — active in the current `trigger_config.json` |
| Wire | RS-485 over USB serial adapter | Wi-Fi / Ethernet, plain TCP |
| Protocol | Modbus RTU, 115200 baud, coil writes (`WriteSingleCoil`) | HTTP POST, body `"1"` or `"0"`, one URL per logical channel |
| Target | PLC at a configured COM port / slave ID | Small networked controller at `http://192.168.4.1/<n>` |
| Timeout handling | 500ms read/write, 1 retry; `TryRecover()` flushes the bus, `TryReconnect()` reopens the port | 3s HTTP timeout (short on purpose — a stalled controller must not stall the conveyor loop) |
| Failure behavior | Coil write fails silently into `LastError`; the trigger loop is not blocked | Same — errors are logged (`[HTTP-OUT] ... FAILED`) but never throw into the pipeline |

Six logical channels exist regardless of transport: `ReadyT1`, `ReadyT2` (the busy/idle handshake per conveyor), and four verdict outputs — `Cam1Rework`, `Cam1Reject`, `Cam234Reject`, `Cam2Rework`. Each maps to either a Modbus coil address or an HTTP URL, configured independently in `trigger_config.json`.

> **Why this branch exists.** The branch name, `migration/modbus-to-http`, matches what's in the code: Modbus is fully preserved (nothing was deleted), and HTTP was added alongside it as a selectable transport. The live config on this branch already has HTTP switched on — Modbus is kept as the fallback/rollback path.

---

## 11. Configuration files

| File | Controls |
|---|---|
| `Assets/trigger_config.json` | Communication mode (modbus/http), serial port settings, HTTP endpoint URLs, per-channel coil addresses/delays, conflict priority, geometry method for CAM1. |
| `Assets/camera_slots.json` | Which physical camera device index maps to which display slot (CAM1–4), detector/skip-geo flags, trigger group assignment, per-camera capture delay. Written by the in-app Camera Setup dialog. |
| `Assets/model1_tuned_thresholds.json` / `model2_tuned_thresholds.json` | Acceptable lo/hi ranges for the 6 geometric metrics, per product model. Only 6 of the ~18 fields present are actually read. |
| `Assets/model*_3001/3002_measurements_stats.csv` | The threshold source actually loaded by `InspectionService` today (per trigger-group, per model) — supersedes the JSON files above in the current code path. |
| `Assets/maskrcnn_oring_combined.onnx` | The active defect-detection model, loaded once at startup. |
| `Assets/yolo11n_seg_contour.onnx` | The active geometry-contour model. |
| `gpu_init.log` | Not a config file — a fresh diagnostic log written every startup by `MaskRCNNDetector.LogDiag`. First place to look when GPU init or a trigger cycle misbehaves. |

---

## 12. Where the existing docs and the code disagree

This repository already contains `README.md`, `RoboViz/ARCHITECTURE.md`, and `docs/hardware-trigger-architecture.md`. They're useful for history, but a couple of load-bearing claims in them no longer match what's on disk. Worth knowing before trusting them at face value:

- **PatchCore is documented but not present.** `ARCHITECTURE.md` describes a dual-detector design (Mask R-CNN on CAM1/3, PatchCore on CAM2/4). There is no `PatchCoreDetector.cs` in the codebase — every camera now runs the same combined Mask R-CNN model.
- **Geometry for CAM2 changed methods.** `PERFORMANCE_ANALYSIS.md` documents a slow, CPU-bound adaptive-threshold pipeline for CAM2 (~1.5s) and proposes tuning its block size. The current code instead replaced that entire method with the GPU-friendly YOLO11n-seg contour model (`MeasureCam2`) — the bottleneck it describes should no longer exist in this form.
- **README's "4-camera Parallel.For batch" describes the manual test path, not the live path.** The live hardware-trigger pipeline (Fig. 3) is a producer/consumer design per trigger group, added after that README section was written. The old description still applies to the "Analyze" button with a loaded test image.
- **`docs/hardware-trigger-architecture.md` is the most current** of the three and matches the code closely — it documents exactly the sentinel-waiter + consumer design this report also describes.

> **Recommendation.** Update or retire `ARCHITECTURE.md` and the CAM2-performance section of `PERFORMANCE_ANALYSIS.md` the next time either area is touched, so a future reader doesn't go looking for `PatchCoreDetector.cs` or tune an AdaptiveThreshold call that no longer runs.

---

## 13. New developer checklist

1. **Install the toolchain.** .NET 10 SDK, an NVIDIA GPU driver (572.xx+ for Blackwell / 528.xx+ for Ada / 472.xx+ for Ampere), CUDA Toolkit 12.4+, and cuDNN 9 (easiest via `pip install nvidia-cudnn-cu12`). Full detail in `README.md`.
2. **Install the HikRobot MVS SDK** if you'll connect real cameras — the app expects its runtime DLLs at `C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64` (configurable via `CameraManager.MvsRuntimePath`).
3. **Build and run once with no hardware attached.** `cd RoboViz && dotnet build && dotnet run`, or open `RoboViz.sln` in Visual Studio 2022 17.14+. The app should still load its models and reach "Model ready" even with zero cameras found — camera enumeration failures are non-fatal.
4. **Exercise the pipeline without any hardware** using *Load Image* then *Analyze* in the UI — this drives the exact same `InspectionService.InspectMaskRCNN()` code as the live trigger path (Fig. 4), just on a static file instead of a camera frame, and writes outputs through whichever transport is configured.
5. **Read the source in this order** — each file assumes the previous one: `InspectionService.cs` → `ThresholdConfig.cs` → `OringMeasurement.cs` → `YoloContourDetector.cs` → `MaskRCNNDetector.cs` → `CameraManager.cs` → `TriggerService.cs` → `OutputCommunicationService.cs` / `ModbusService.cs` → `MainWindow.xaml.cs`.
6. **Understand the two config files that make this deployment-specific:** `Assets/trigger_config.json` (comms mode, controller address, coil timing) and `Assets/camera_slots.json` (which physical camera is which). Both are plain JSON and safe to hand-edit or regenerate from the in-app dialogs.
7. **Know your two debug surfaces.** `gpu_init.log` (rewritten every launch) for model/GPU problems; the Visual Studio Debug Output window for everything else — trigger-cycle traces are tagged `[Pipeline-G{n}] STAGE n`, HTTP writes are tagged `[HTTP-OUT]`, Modbus is tagged `[Modbus]`.
8. **Before touching the output/coil logic**, re-read [§8](#8-output-decision-logic) and confirm which `ConflictPriority` the target site actually wants — it changes real machine behavior on the line, not just a UI label.
9. **If asked to "finish the HTTP migration,"** check first whether the ask is code (it already works end-to-end) or documentation (README/ARCHITECTURE still describe Modbus as primary — see [§12](#12-where-the-existing-docs-and-the-code-disagree)) or operational (flipping `CommunicationMode` and confirming the controller's endpoints match `HttpOutputs` in `trigger_config.json`).

---

## 14. Glossary

| Term | Meaning |
|---|---|
| **ONNX** | A common file format for trained AI models, so they can run outside the framework (PyTorch, etc.) that trained them. |
| **CUDA / cuDNN** | NVIDIA's GPU programming platform (CUDA) and its deep-learning acceleration library (cuDNN). Together they let the Mask R-CNN model run in milliseconds instead of seconds. |
| **Mask R-CNN** | A neural network architecture that finds objects in an image *and* outlines their exact pixel shape (a "mask"), not just a bounding box. |
| **YOLO / YOLO-seg** | A fast object-detection network family; the "-seg" variant also produces a pixel mask per detection, which this app converts into a geometric contour. |
| **Modbus RTU** | A decades-old, very common industrial protocol for talking to PLCs over a simple serial cable (RS-485). Data points are addressed as numbered "coils" (on/off) or "registers" (numeric). |
| **RS-485** | The electrical cabling standard Modbus RTU typically runs over — a twisted pair, tolerant of factory-floor electrical noise over long cable runs. |
| **PLC** | Programmable Logic Controller — the ruggedized industrial computer that actually operates motors, air-jets, and gates on the physical line. |
| **GigE camera** | A machine-vision camera that streams images over a Gigabit Ethernet cable, as opposed to USB. |
| **Hardware trigger** | A camera mode where an electrical pulse on a dedicated input pin — not software — tells the camera exactly when to expose a frame. Removes software/network jitter from the capture timing. |
| **Opto-isolated input** | An electrically isolated input pin (via an opto-coupler) used for the trigger signal, protecting the camera's electronics from voltage spikes on the sensor line. |
| **Thread vs. Task** | A *thread* here is a dedicated, named OS thread that lives for the whole app run (e.g. a camera grab thread). A *task* (`Task.Run`) is short-lived work borrowed from the shared .NET ThreadPool and returned when done. |
| **Producer / consumer** | A concurrency pattern where one thread ("producer") only adds work items to a queue, and a separate thread ("consumer") only takes items off and processes them — used here so a slow inspection never causes a missed sensor trigger. |
| **Coil** | Modbus terminology for a single on/off output bit — e.g. "reject coil" is the bit a PLC watches to know whether to fire the reject mechanism. |
| **Dispatcher (WPF)** | WPF's mechanism for safely running code on the UI thread from a background thread — required because UI elements can only be touched by the thread that created them. |

---

*Compiled from the state of `ARCHITECTURE.md`, `README.md`, `docs/hardware-trigger-architecture.md`, `PERFORMANCE_ANALYSIS.md`, and a direct read of the C# source under `RoboViz/` on branch `migration/modbus-to-http`. Where the docs and the code disagreed, the code won — see §12 for specifics.*
