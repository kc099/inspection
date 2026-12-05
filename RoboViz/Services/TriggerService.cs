using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace RoboViz;

/// <summary>
/// Hardware-trigger inspection pipeline.
///
/// One worker thread per armed camera. Each worker blocks until ITS camera delivers a new frame and
/// immediately inspects it, so a camera's inference starts the moment its own frame arrives (in the factory
/// CAM4/CAM3 frames arrive ~60-110 ms before the larger CAM2 frame; the previous design waited for CAM2).
/// Frames of one trigger group that arrive within <see cref="TriggerConfig.SetWindowMs"/> of each other form
/// one part.
///
/// The output coil for a part is fired as soon as the verdicts known so far determine it (e.g. with rework
/// priority a CAM2 geometry REWORK fires the rework coil without waiting for the CAM3/CAM4 Mask R-CNNs), using
/// exactly the same verdict-to-coil rules as before. Result overlays, frame saving and the UI update happen
/// after the decision, off the time-critical path.
/// </summary>
public class TriggerService : IDisposable
{
    private readonly OutputCommunicationService _outputs;
    private readonly IFrameSource? _cameras;
    private readonly InspectionService? _inspection;
    private readonly TriggerConfig _config;
    private readonly CameraSlotConfig[] _cameraSlots;
    private readonly Action<TriggerResultEvent> _onResult;
    private readonly FrameSaver? _frameSaver;

    private readonly Dictionary<int, GroupPipeline> _groups = [];
    private Thread[] _workers = [];
    private volatile bool _running;

    public bool IsRunning => _running;

    /// <summary>
    /// Parts in a row that had no frame from <paramref name="slot"/> while another camera of its trigger group delivered,
    /// and when the first of them came (null when the camera delivered for the latest part). For the tile status.
    /// </summary>
    public (int Count, DateTime? Since) GetMissedParts(int slot)
    {
        if (!_running) return (0, null);
        try
        {
            foreach (var g in _groups.Values.ToArray())
                if (g.TryGetMissed(slot, out int count, out DateTime since))
                    return count > 0 ? (count, since) : (0, null);
        }
        catch { }
        return (0, null);
    }

    /// <summary>Raised (on a worker thread) as soon as the output decision for a part is known.</summary>
    public event Action<CoilDecision>? CoilDecided;

    /// <param name="outputs">Shared output transport for Modbus or HTTP writes.</param>
    /// <param name="cameras">Frame source (CameraManager), or null if cameras not streaming.</param>
    /// <param name="inspection">InspectionService, or null if model not loaded.</param>
    /// <param name="config">Trigger configuration from file.</param>
    /// <param name="cameraSlots">Per-camera configuration (detector, trigger group, delay).</param>
    /// <param name="onResult">Callback invoked on a worker thread with results (caller must marshal to UI).</param>
    /// <param name="onPollStatus">Unused; kept for backward compatibility.</param>
    /// <param name="frameSaver">Optional background archiver for captured frames (null = never save).</param>
    public TriggerService(
        OutputCommunicationService outputs,
        IFrameSource? cameras,
        InspectionService? inspection,
        TriggerConfig config,
        CameraSlotConfig[] cameraSlots,
        Action<TriggerResultEvent> onResult,
        Action<TriggerPollStatus>? onPollStatus = null,
        FrameSaver? frameSaver = null)
    {
        _outputs = outputs;
        _cameras = cameras;
        _inspection = inspection;
        _config = config;
        _cameraSlots = cameraSlots;
        _onResult = onResult;
        _frameSaver = frameSaver;
        _ = onPollStatus;

        string camStatus = cameras == null ? "NULL" : (cameras.IsStreaming ? "streaming" : "initialized");
        string inspStatus = inspection == null ? "NULL" : "loaded";
        int t1Count = cameraSlots.Count(c => c.TriggerGroup == 1 && c.DeviceIndex >= 0);
        int t2Count = cameraSlots.Count(c => c.TriggerGroup == 2 && c.DeviceIndex >= 0);
        Debug.WriteLine($"[TriggerService] cameras={camStatus}, inspection={inspStatus}, T1={t1Count} cams, T2={t2Count} cams");
        MaskRCNNDetector.LogDiag($"[TriggerService] Created: cameras={camStatus}, inspection={inspStatus}, T1={t1Count}, T2={t2Count}");
    }

    public void Start()
    {
        if (_running) return;
        _running = true;

        if (_cameras == null)
        {
            Debug.WriteLine("[TriggerService] No cameras — trigger events will be empty.");
            MaskRCNNDetector.LogDiag("[Trigger] Started (no cameras).");
            return;
        }

        var armed = _cameraSlots.Where(c => c.DeviceIndex >= 0).OrderBy(c => c.Slot).ToArray();
        foreach (var grp in armed.GroupBy(c => c.TriggerGroup).OrderBy(g => g.Key))
        {
            _groups[grp.Key] = new GroupPipeline(this, grp.Key, [.. grp]);
            // READY = 1: idle and willing to accept the first trigger.
            SetReady(grp.Key, true);
        }

        _workers = new Thread[armed.Length];
        for (int i = 0; i < armed.Length; i++)
        {
            var cfg = armed[i];
            var group = _groups[cfg.TriggerGroup];
            long startSeq = _cameras.GetFrameSequence(cfg.Slot); // ignore frames from before Start()
            _workers[i] = new Thread(() => CameraWorkerLoop(cfg, group, startSeq))
            {
                IsBackground = true,
                Name = $"InspectWorker_CAM{cfg.Slot + 1}",
            };
            _workers[i].Start();
        }

        Debug.WriteLine($"[Trigger] Started: {_groups.Count} group(s), {armed.Length} camera worker(s), part window {_config.SetWindowMs} ms.");
        MaskRCNNDetector.LogDiag($"[Trigger] Started: {_groups.Count} group(s), {armed.Length} camera worker(s) [hardware trigger mode].");
    }

    /// <summary>Kept for backward compatibility; same as <see cref="Start"/>.</summary>
    public void StartHardwareMode() => Start();

    public void Stop()
    {
        if (!_running) return;
        _running = false;

        // Drop READY for all groups — system is no longer accepting triggers.
        foreach (var group in _groups.Keys)
        {
            try { SetReady(group, false); } catch { }
        }

        var workers = _workers;
        _workers = [];
        _ = Task.Run(() =>
        {
            foreach (var w in workers)
                w?.Join(3000);
            Debug.WriteLine("[Trigger] All camera workers joined.");
        });

        MaskRCNNDetector.LogDiag("[Trigger] Stopped.");
    }

    /// <summary>
    /// Drive the per-group READY handshake coil.
    ///   READY = 1 → this trigger group is idle and willing to accept the next hardware trigger.
    ///   READY = 0 → a part is currently being processed for this group.
    /// </summary>
    private void SetReady(int triggerGroup, bool ready)
    {
        var channel = triggerGroup == 1 ? OutputChannel.ReadyT1 : OutputChannel.ReadyT2;

        // HTTP: fire-and-forget so a worker is never blocked waiting for the output board.
        // Modbus: synchronous (ModbusService serialises bus access).
        if (string.Equals(_config.CommunicationMode, "http", StringComparison.OrdinalIgnoreCase))
        {
            _ = Task.Run(() =>
            {
                if (!_outputs.Write(channel, ready))
                    Debug.WriteLine($"[Trigger] Ready_T{triggerGroup}={(ready ? 1 : 0)} HTTP write FAILED: {_outputs.LastError}");
                else
                    Debug.WriteLine($"[Trigger] Ready_T{triggerGroup}={(ready ? 1 : 0)} HTTP OK");
            });
            return;
        }

        if (!_outputs.Write(channel, ready))
            Debug.WriteLine($"[Trigger] Ready_T{triggerGroup}={(ready ? 1 : 0)} write FAILED: {_outputs.LastError}");
        else
            Debug.WriteLine($"[Trigger] Ready_T{triggerGroup}={(ready ? 1 : 0)}");
    }

    // ── Camera workers ─────────────────────────────────────────────────────────────────────────

    private void CameraWorkerLoop(CameraSlotConfig cfg, GroupPipeline group, long lastSeq)
    {
        Debug.WriteLine($"[Pipeline-G{group.Id}] CAM {cfg.Slot + 1} worker armed (skipGeo={cfg.SkipGeoMeasurement}).");
        while (_running)
        {
            CameraFrame? frame;
            try
            {
                frame = _cameras!.WaitForFrameAfter(cfg.Slot, lastSeq, 500);
            }
            catch (Exception ex)
            {
                RuntimeLog.WriteLimited($"wait-{cfg.Slot}", TimeSpan.FromMinutes(1),
                    () => $"[Trigger] CAM {cfg.Slot + 1}: taking the frame failed: {ex.Message}");
                Thread.Sleep(100);
                continue;
            }
            if (frame == null) continue;
            if (frame.Sequence > lastSeq + 1)
                Debug.WriteLine($"[Pipeline-G{group.Id}] CAM {cfg.Slot + 1}: {frame.Sequence - lastSeq - 1} frame(s) arrived while busy and were skipped");
            lastSeq = frame.Sequence;

            try
            {
                ProcessFrame(cfg, group, frame);
            }
            catch (Exception ex)
            {
                RuntimeLog.Write($"[Trigger] CAM {cfg.Slot + 1}: worker error: {ex}");
            }
        }
        Debug.WriteLine($"[Pipeline-G{group.Id}] CAM {cfg.Slot + 1} worker stopped.");
    }

    private void ProcessFrame(CameraSlotConfig cfg, GroupPipeline group, CameraFrame frame)
    {
        // Copy pixels for the archive before inference touches the bitmap (GDI+ forbids concurrent LockBits).
        FrameSnapshot? snapshot = null;
        try
        {
            snapshot = _frameSaver?.Enabled == true ? FrameSaver.Snapshot([frame.Image])[0] : null;
        }
        catch (Exception ex)
        {
            RuntimeLog.WriteLimited($"snapshot-{cfg.Slot}", TimeSpan.FromMinutes(1),
                () => $"[Trigger] CAM {cfg.Slot + 1}: copy for frame saving failed, frame not saved: {ex.Message}");
        }
        var part = group.AddFrame(cfg.Slot, frame, snapshot);

        // Once the frame belongs to a part, the part must get this camera's verdict and completion whatever happens,
        // or it never finishes (no result, READY stays low). Any exception: this camera's verdict is PASS.
        bool verdictGiven = false;
        InspectionResult? result = null;
        try
        {
            var sw = Stopwatch.StartNew();
            try
            {
                result = _inspection != null
                    ? _inspection.Inspect(frame.Image, group.Id, cfg.SkipGeoMeasurement, cfg.Slot)
                    : Error("Not ready: model not loaded");
            }
            catch (Exception ex)
            {
                RuntimeLog.Write($"[Trigger] Part #{part.Id}: CAM {cfg.Slot + 1} inspection FAILED - this camera passes the part: {ex}");
                result = InspectionResult.PassAfterError($"Inspection failed: {ex.Message}");
            }
            long inspectMs = sw.ElapsedMilliseconds;

            // Decide (and possibly fire) the output coil before spending time on overlays.
            group.OnVerdict(part, cfg.Slot, result, inspectMs);
            verdictGiven = true;

            try
            {
                if (_inspection != null) _inspection.BuildOverlay(result, frame.Image, cfg.Slot);
                else result.OverlayImage = frame.Image;
            }
            catch (Exception ex)
            {
                RuntimeLog.WriteLimited($"overlay-{cfg.Slot}", TimeSpan.FromMinutes(1),
                    () => $"[Trigger] CAM {cfg.Slot + 1}: overlay failed, raw frame shown: {ex.Message}");
                result.OverlayImage = frame.Image;
            }
            if (!ReferenceEquals(result.OverlayImage, frame.Image))
                frame.Image.Dispose();
        }
        catch (Exception ex)
        {
            RuntimeLog.Write($"[Trigger] Part #{part.Id}: CAM {cfg.Slot + 1} processing failed - this camera passes the part: {ex}");
            if (!verdictGiven)
            {
                result = InspectionResult.PassAfterError($"Processing failed: {ex.Message}");
                result.OverlayImage = frame.Image;
                try { group.OnVerdict(part, cfg.Slot, result, 0); }
                catch (Exception ex2) { RuntimeLog.Write($"[Trigger] Part #{part.Id}: CAM {cfg.Slot + 1} verdict failed: {ex2}"); }
            }
        }
        finally
        {
            try { group.OnCompleted(part, cfg.Slot); }
            catch (Exception ex) { RuntimeLog.Write($"[Trigger] Part #{part.Id}: CAM {cfg.Slot + 1} completion failed: {ex}"); }
        }
    }

    private static InspectionResult Error(string message) => new()
    {
        Verdict = "ERROR",
        ErrorMessage = message,
        FailReasons = [message],
    };

    // ── Output coils ───────────────────────────────────────────────────────────────────────────

    /// <summary>Output to fire for a part.</summary>
    private sealed record CoilAction(OutputChannel Channel, int DelayMs, string Label, ushort Coil);

    /// <summary>
    /// Decide the coil for a part from the verdicts known so far, with the same verdict-to-coil rules as before.
    /// Returns false while the outcome can still change. <paramref name="known"/>(slot) is true once that
    /// camera's verdict is final or the camera is missing; <paramref name="verdict"/>(slot) is null for a
    /// missing camera, exactly like an absent result before.
    /// </summary>
    private bool TryDecide(int triggerGroup, Func<int, bool> known, Func<int, string?> verdict, out CoilAction? action)
    {
        action = null;
        var oc = _config.OutputCoils;

        if (triggerGroup == 1)
        {
            if (!known(0)) return false;
            string? cam1 = verdict(0);
            if (cam1 == "REWORK") action = new(OutputChannel.Cam1Rework, oc.Cam1_ReworkDelayMs, "Cam1_Rework", oc.Cam1_ReworkCoil);
            else if (cam1 == "REJECT") action = new(OutputChannel.Cam1Reject, oc.Cam1_RejectDelayMs, "Cam1_Reject", oc.Cam1_RejectCoil);
            return true;
        }

        if (triggerGroup == 2)
        {
            var reject = new CoilAction(OutputChannel.Cam234Reject, oc.Cam234_RejectDelayMs, "Cam234_Reject", oc.Cam234_RejectCoil);
            var rework = new CoilAction(OutputChannel.Cam2Rework, oc.Cam2_ReworkDelayMs, "Cam2_Rework", oc.Cam2_ReworkCoil);
            int[] slots = [1, 2, 3];
            bool allKnown = slots.All(known);
            bool anyReject = slots.Any(s => known(s) && verdict(s) == "REJECT");
            bool cam2Known = known(1);
            bool cam2Rework = cam2Known && verdict(1) == "REWORK";
            bool rejectPriority = !string.Equals(oc.ConflictPriority, "rework", StringComparison.OrdinalIgnoreCase);

            if (rejectPriority)
            {
                // Any REJECT wins outright; REWORK only once no camera can still reject.
                if (anyReject) { action = reject; return true; }
                if (!allKnown) return false;
                if (cam2Rework) action = rework;
                return true;
            }

            // Rework priority: CAM2 REWORK wins outright; REJECT only once CAM2 is known not to be REWORK.
            if (cam2Rework) { action = rework; return true; }
            if (cam2Known && anyReject) { action = reject; return true; }
            return allKnown;
        }

        return true; // other groups have no output coils
    }

    /// <summary>
    /// Turn a coil ON once its delay has elapsed since <paramref name="referenceTime"/> (the moment the
    /// sentinel camera captured the part), hold it for CoilOnDurationMs, then turn it OFF.
    /// Capture and inference time are consumed out of the delay, not added to it.
    /// </summary>
    private bool ActivateCoil(CoilAction a, DateTime referenceTime, out string? err)
    {
        int durationMs = _config.OutputCoils.CoilOnDurationMs;
        try
        {
            double elapsedMs = (DateTime.Now - referenceTime).TotalMilliseconds;
            if (elapsedMs > a.DelayMs)
                Debug.WriteLine($"[Trigger] {a.Label} DEADLINE MISSED: {elapsedMs:F0}ms since capture > {a.DelayMs}ms delay, firing late");
            else
                WaitUntil(referenceTime.AddMilliseconds(a.DelayMs));

            double onAtMs = (DateTime.Now - referenceTime).TotalMilliseconds;
            if (!_outputs.Write(a.Channel, true))
            {
                err = $"Write ON failed for {a.Label}: {_outputs.LastError}";
                Debug.WriteLine($"[Trigger] {err}");
                return false;
            }
            Debug.WriteLine($"[Trigger] {a.Label} ON (target {a.DelayMs}ms, write issued at {onAtMs:F1}ms, acknowledged at {(DateTime.Now - referenceTime).TotalMilliseconds:F1}ms after capture)");

            if (durationMs > 0)
                Thread.Sleep(durationMs);

            if (!_outputs.Write(a.Channel, false))
            {
                err = $"Write OFF failed for {a.Label}: {_outputs.LastError}";
                Debug.WriteLine($"[Trigger] {err}");
                return false;
            }
            Debug.WriteLine($"[Trigger] {a.Label} OFF (held {durationMs}ms)");
            err = null;
            return true;
        }
        catch (Exception ex)
        {
            err = $"{a.Label} exception: {ex.Message}";
            Debug.WriteLine($"[Trigger] {err}");
            return false;
        }
    }

    /// <summary>
    /// Block until <paramref name="deadline"/>. Thread.Sleep has ~15.6 ms granularity on Windows at the
    /// default timer resolution, so sleep coarsely and spin the last stretch to land within ~1 ms.
    /// </summary>
    private static void WaitUntil(DateTime deadline)
    {
        const double spinWindowMs = 20;
        double remainingMs = (deadline - DateTime.Now).TotalMilliseconds;
        if (remainingMs > spinWindowMs)
            Thread.Sleep((int)(remainingMs - spinWindowMs));
        while (DateTime.Now < deadline)
            Thread.SpinWait(50);
    }

    // ── Per-group part assembly ────────────────────────────────────────────────────────────────

    /// <summary>One part = the frames of one trigger group's cameras for a single trigger.</summary>
    private sealed class Part(long id, DateTime firstArrival)
    {
        public long Id { get; } = id;
        public DateTime FirstArrival { get; } = firstArrival;
        public Stopwatch Clock { get; } = Stopwatch.StartNew();
        public Dictionary<int, CameraFrame> Frames { get; } = [];
        public Dictionary<int, FrameSnapshot?> Snapshots { get; } = [];
        public Dictionary<int, InspectionResult> Results { get; } = [];
        public Dictionary<int, (long ArrivedAtMs, long InspectMs, long KnownAtMs)> Timing { get; } = [];
        public Dictionary<int, DateTime> VerdictAt { get; } = [];
        public HashSet<int> Completed { get; } = [];
        public HashSet<int> Missing { get; } = [];
        public bool WindowClosed { get; set; }
        public bool Finalized { get; set; }
        public bool Decided { get; set; }
        public string DecisionText { get; set; } = "";
        public Timer? WindowTimer { get; set; }
    }

    private sealed class GroupPipeline
    {
        private readonly TriggerService _owner;
        private readonly CameraSlotConfig[] _slots;
        private readonly int _sentinelSlot;
        private readonly object _lock = new();
        private Part? _current;
        private int _openParts;
        private long _nextId;

        public int Id { get; }

        public GroupPipeline(TriggerService owner, int id, CameraSlotConfig[] slots)
        {
            _owner = owner;
            Id = id;
            _slots = slots;
            _sentinelSlot = slots.Min(s => s.Slot); // the camera the coil delays are referenced to (as before)
        }

        private int WindowMs => Math.Max(50, _owner._config.SetWindowMs);

        /// <summary>Attach a frame to the part it belongs to, opening a new part if needed.</summary>
        public Part AddFrame(int slot, CameraFrame frame, FrameSnapshot? snapshot)
        {
            Part part;
            Part? completedByClose = null;
            bool becameBusy = false;
            lock (_lock)
            {
                var cur = _current;
                bool join = cur != null && !cur.Finalized && !cur.Frames.ContainsKey(slot)
                            && (frame.ArrivalTime - cur.FirstArrival).TotalMilliseconds <= WindowMs;
                if (join)
                {
                    part = cur!;
                    part.Missing.Remove(slot); // a busy worker may attach its frame after the window timer fired
                }
                else
                {
                    if (cur != null && !cur.WindowClosed && CloseWindowLocked(cur))
                        completedByClose = cur;

                    part = new Part(++_nextId, frame.ArrivalTime);
                    _current = part;
                    becameBusy = ++_openParts == 1;
                    var timerPart = part;
                    part.WindowTimer = new Timer(_ => OnWindowElapsed(timerPart), null, WindowMs, Timeout.Infinite);
                    Debug.WriteLine($"[Pipeline-G{Id}] Part #{part.Id} opened by CAM {slot + 1} frame at {frame.ArrivalTime:HH:mm:ss.fff}");
                }

                part.Frames[slot] = frame;
                part.Snapshots[slot] = snapshot;
                part.Timing[slot] = ((long)(frame.ArrivalTime - part.FirstArrival).TotalMilliseconds, 0, 0);
                if (_slots.All(s => part.Frames.ContainsKey(s.Slot)))
                    part.WindowClosed = true; // every camera reported: no need to wait for the window
            }

            if (becameBusy) _owner.SetReady(Id, false);
            if (completedByClose != null) FinalizePart(completedByClose);
            return part;
        }

        public void OnVerdict(Part part, int slot, InspectionResult result, long inspectMs)
        {
            lock (_lock)
            {
                part.Results[slot] = result;
                var t = part.Timing[slot];
                part.Timing[slot] = (t.ArrivedAtMs, inspectMs, part.Clock.ElapsedMilliseconds);
                part.VerdictAt[slot] = DateTime.Now;
                TryDecideLocked(part, force: false);
            }
        }

        public void OnCompleted(Part part, int slot)
        {
            bool complete;
            lock (_lock)
            {
                part.Completed.Add(slot);
                complete = IsCompleteLocked(part);
                if (complete) part.Finalized = true;
            }
            if (complete) FinalizePart(part);
        }

        private void OnWindowElapsed(Part part)
        {
            try
            {
                bool complete;
                lock (_lock)
                {
                    if (part.Finalized || part.WindowClosed) return;
                    complete = CloseWindowLocked(part);
                }
                if (complete) FinalizePart(part);
            }
            catch (Exception ex)
            {
                // Timer callback: an exception here would end the whole program.
                RuntimeLog.Write($"[Pipeline-G{Id}] Part #{part.Id}: window close failed: {ex}");
            }
        }

        // ── Missing-camera watchdog ──
        // A camera of this group that sends no frame for a part while another camera of the group did is "missing".
        // The part is decided by the cameras that delivered (a missing camera never rejects; user decision
        // 2026-12-05). After MissesBeforeReconnect such parts in a row the camera source is asked to re-open that
        // camera (it does so only if the camera really received nothing), and again every ReRequestEvery parts after.
        private const int MissesBeforeReconnect = 3;
        private const int ReRequestEvery = 10;
        private readonly Dictionary<int, (int Count, DateTime Since)> _missed = [];

        /// <summary>Parts in a row without a frame from <paramref name="slot"/> (while others delivered), and the
        /// first one's time.</summary>
        public bool TryGetMissed(int slot, out int count, out DateTime since)
        {
            lock (_lock)
            {
                if (_missed.TryGetValue(slot, out var m)) { count = m.Count; since = m.Since; return true; }
            }
            count = 0;
            since = default;
            return _slots.Any(s => s.Slot == slot);
        }

        private void TrackMissing(Part part, string verdicts)
        {
            var missing = new List<(int Slot, int Count, DateTime Since)>();
            var back = new List<(int Slot, int Count, DateTime Since)>();
            lock (_lock)
            {
                if (part.Frames.Count == 0) return;
                foreach (var s in _slots)
                {
                    if (part.Frames.ContainsKey(s.Slot))
                    {
                        if (_missed.Remove(s.Slot, out var m)) back.Add((s.Slot, m.Count, m.Since));
                    }
                    else
                    {
                        var m = _missed.TryGetValue(s.Slot, out var prev) ? (prev.Count + 1, prev.Since) : (1, part.FirstArrival);
                        _missed[s.Slot] = m;
                        missing.Add((s.Slot, m.Item1, m.Item2));
                    }
                }
            }

            string delivered = string.Join(", ", part.Frames.Keys.OrderBy(k => k).Select(k => $"CAM{k + 1}"));
            foreach (var (slot, count, since) in back)
                RuntimeLog.Write($"[Pipeline-G{Id}] CAM {slot + 1} frames are back (part #{part.Id}) after {count} part(s) " +
                                 $"without them since {since:HH:mm:ss.fff}");
            foreach (var (slot, count, since) in missing)
            {
                string text = $"[Pipeline-G{Id}] Part #{part.Id}: no frame from CAM {slot + 1} within {WindowMs} ms " +
                              $"({count} part(s) in a row since {since:HH:mm:ss.fff}); decided by {delivered}: {verdicts}";
                if (count == 1) RuntimeLog.Write(text);
                else RuntimeLog.WriteLimited($"missing-G{Id}-{slot}", TimeSpan.FromMinutes(1), () => text);

                if (count == MissesBeforeReconnect || (count > MissesBeforeReconnect && (count - MissesBeforeReconnect) % ReRequestEvery == 0))
                {
                    try
                    {
                        _owner._cameras?.RequestReconnect(slot,
                            $"no frame in {count} trigger-{Id} parts in a row (since {since:HH:mm:ss}) while {delivered} delivered", since);
                    }
                    catch (Exception ex)
                    {
                        RuntimeLog.Write($"[Pipeline-G{Id}] CAM {slot + 1}: reconnect request failed: {ex.Message}");
                    }
                }
            }
        }

        /// <summary>Mark cameras that sent nothing as missing. Returns true if the part is now complete.</summary>
        private bool CloseWindowLocked(Part part)
        {
            part.WindowClosed = true;
            foreach (var s in _slots)
            {
                if (!part.Frames.ContainsKey(s.Slot) && part.Missing.Add(s.Slot))
                    Debug.WriteLine($"[Pipeline-G{Id}] Part #{part.Id}: CAM {s.Slot + 1} sent no frame within {WindowMs} ms — treated as missing");
            }
            TryDecideLocked(part, force: false);
            bool complete = IsCompleteLocked(part);
            if (complete) part.Finalized = true;
            return complete;
        }

        private static bool IsCompleteLocked(Part part) =>
            !part.Finalized && part.WindowClosed && part.Frames.Keys.All(part.Completed.Contains);

        private void TryDecideLocked(Part part, bool force)
        {
            if (part.Decided) return;

            bool Known(int slot) =>
                part.Results.ContainsKey(slot) || part.Missing.Contains(slot) || _slots.All(s => s.Slot != slot);
            string? Verdict(int slot) => part.Results.TryGetValue(slot, out var r) ? r.Verdict : null;

            if (!_owner.TryDecide(Id, Known, Verdict, out var action) && !force)
                return;

            DateTime? reference = ReferenceTime(part);
            if (action != null && reference == null && !force && !part.WindowClosed)
                return; // need a time base for the coil delay: wait for the sentinel frame (or the window)
            DateTime refTime = reference ?? part.FirstArrival;

            part.Decided = true;
            long decidedAtMs = part.Clock.ElapsedMilliseconds;
            part.DecisionText = action == null
                ? $"no coil (decided {decidedAtMs} ms after first frame)"
                : $"{action.Label} decided {decidedAtMs} ms after first frame, {(DateTime.Now - refTime).TotalMilliseconds:F0} ms after capture (coil delay {action.DelayMs} ms)";
            Debug.WriteLine($"[Pipeline-G{Id}] Part #{part.Id}: {part.DecisionText}");

            try { _owner.CoilDecided?.Invoke(new CoilDecision(Id, action?.Label, DateTime.Now, refTime, part.FirstArrival)); }
            catch { }

            if (action != null)
            {
                long partId = part.Id;
                _ = Task.Run(() =>
                {
                    bool ok = _owner.ActivateCoil(action, refTime, out string? err);
                    Debug.WriteLine($"[Pipeline-G{Id}] Part #{partId}: {action.Label}@{action.Coil} {(ok ? "done" : "FAILED: " + err)}");
                });
            }
        }

        /// <summary>
        /// Time the coil delays are measured from: the sentinel (lowest-slot) camera's capture time, as before.
        /// If that frame is not in yet, it is derived from another camera's capture time and the configured
        /// trigger delays (all cameras see the same trigger edge).
        /// </summary>
        private DateTime? ReferenceTime(Part part)
        {
            if (part.Frames.TryGetValue(_sentinelSlot, out var s))
                return s.CaptureTime ?? s.ArrivalTime;

            double sentinelDelayMs = _slots.First(c => c.Slot == _sentinelSlot).TriggerDelayUs / 1000.0;
            foreach (var (slot, f) in part.Frames)
            {
                if (f.CaptureTime is DateTime ct)
                {
                    double delayMs = _slots.First(c => c.Slot == slot).TriggerDelayUs / 1000.0;
                    return ct.AddMilliseconds(sentinelDelayMs - delayMs);
                }
            }
            return null;
        }

        private void FinalizePart(Part part)
        {
            part.WindowTimer?.Dispose();
            lock (_lock) { TryDecideLocked(part, force: true); }

            var present = part.Results.Keys.Where(part.Frames.ContainsKey).OrderBy(s => s).ToArray();
            var results = present.Select(s => part.Results[s]).ToArray();
            long batchMs = part.Clock.ElapsedMilliseconds;

            // End-to-end time: the earliest camera CAPTURE of the part (the part is under that camera; from the
            // camera's own timestamp via CameraClockSync) to the moment the last verdict was known. Null when the
            // camera clocks could not be synced.
            DateTime? lastVerdict = part.VerdictAt.Count > 0 ? part.VerdictAt.Values.Max() : null;
            var captured = present.Where(s => part.Frames[s].CaptureTime != null)
                .Select(s => (Slot: s, At: part.Frames[s].CaptureTime!.Value)).OrderBy(c => c.At).ToList();
            double? captureToVerdictMs = lastVerdict != null && captured.Count > 0
                ? (lastVerdict.Value - captured[0].At).TotalMilliseconds : null;
            double? firstArrivalToVerdictMs = lastVerdict != null
                ? (lastVerdict.Value - part.FirstArrival).TotalMilliseconds : null;

            var timing = string.Join(", ", present.Select(s =>
            {
                var t = part.Timing[s];
                var r = part.Results[s];
                var f = part.Frames[s];
                string capture = f.CaptureTime is DateTime ct && captured.Count > 0
                    ? $"captured +{(ct - captured[0].At).TotalMilliseconds:F0}ms, transfer {(f.ArrivalTime - ct).TotalMilliseconds:F0}ms, "
                    : "";
                return $"CAM{s + 1} {capture}arrived +{t.ArrivedAtMs}ms {r.Verdict} (inspect {t.InspectMs}ms: geo {r.GeoMs} / maskrcnn {r.InferenceMs}, verdict at {t.KnownAtMs}ms)";
            }));
            string endToEnd = captureToVerdictMs is double c2v
                ? $"part under first camera (CAM{captured[0].Slot + 1} capture) -> final verdict {c2v:F0} ms" +
                  (captured.Count < present.Length ? $" [capture time missing for {present.Length - captured.Count} camera(s)]" : "")
                : "capture -> verdict: n/a (camera clocks not synced)";
            Debug.WriteLine($"[Pipeline-G{Id}] Part #{part.Id}: {endToEnd} | first frame arrival -> final verdict {firstArrivalToVerdictMs:F0} ms | {part.DecisionText} | {timing}" +
                            (part.Missing.Count > 0 ? $" | missing: {string.Join(",", part.Missing.Select(m => $"CAM{m + 1}"))}" : ""));

            try
            {
                TrackMissing(part, string.Join(", ", present.Select(s => $"CAM{s + 1} {part.Results[s].Verdict}")) +
                                   $" -> {part.DecisionText}");
            }
            catch (Exception ex)
            {
                RuntimeLog.Write($"[Pipeline-G{Id}] Part #{part.Id}: missing-camera check failed: {ex.Message}");
            }

            if (_owner._frameSaver != null)
            {
                var snaps = present.Select(s => part.Snapshots.GetValueOrDefault(s)).ToArray();
                if (snaps.Any(x => x != null))
                {
                    DateTime stamp = part.Frames.TryGetValue(_sentinelSlot, out var sf) ? sf.ArrivalTime : part.FirstArrival;
                    _owner._frameSaver.Enqueue(snaps, stamp, Id, present);
                }
            }

            try
            {
                _owner._onResult(new TriggerResultEvent
                {
                    Type = Id == 1 ? TriggerType.Trigger1 : TriggerType.Trigger2,
                    Results = results,
                    Slots = present,
                    BatchMs = batchMs,
                    CaptureToVerdictMs = captureToVerdictMs,
                    FirstArrivalToVerdictMs = firstArrivalToVerdictMs,
                    ModbusWriteOk = true,
                    ModbusError = null,
                    CoilsActivated = null,
                });
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[Pipeline-G{Id}] result callback failed: {ex.Message}");
            }

            bool idle;
            lock (_lock) { idle = --_openParts == 0; }
            if (idle && _owner._running) _owner.SetReady(Id, true);
        }
    }

    public void Dispose()
    {
        Stop();
    }
}
