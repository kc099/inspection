# RoboViz — Fix Log

A running, dated record of changes made in response to items tracked in [`docs/bug-review-findings.md`](bug-review-findings.md). Newest entries first. Each entry says what was changed, why, and what was deliberately *not* done (and why), so the reasoning survives even if the code changes further later.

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
