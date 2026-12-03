using System.IO;
using System.Diagnostics;
using System.Drawing;
using RoboViz;

#if BASELINE
/// <summary>
/// Original pipeline: starts when CAM2 (the sentinel, which arrives last) delivers its frame,
/// copies every frame (CameraManager.GetLatestFrame -> new Bitmap) one after another, then
/// runs InspectMaskRCNN for the three cameras in Parallel.For (TriggerService STAGE 3 + 4).
/// </summary>
static class Pipeline
{
    public const string Name = "BASELINE (current code)";

    public static InspectionService Load(string assets, string cam1GeoMethod)
    {
        var yolo = new YoloContourDetector();
        yolo.LoadModel(Path.Combine(assets, "yolo11n_seg_contour.onnx"));
        OringMeasurement.SetCam2YoloDetector(yolo);
        OringMeasurement.LoadCam2Background(Path.Combine(assets, "background.bmp"));
        return new InspectionService(Path.Combine(assets, "maskrcnn_oring_combined.onnx"),
            scoreThreshold: 0.5f, useGpu: true, progress: null, modelName: "Model 2", cam1GeoMethod: cam1GeoMethod);
    }

    public static string Describe() => "YOLO on CPU, sequential frame copies, Parallel.For(InspectMaskRCNN)";

    public static void SelectModel(InspectionService s, string model) => s.SwitchModel(model);

    public static (InspectionResult[] Results, double LatencyMs, long[] CamMs) RunSet(
        InspectionService inspection, Bitmap[] cameraFrames, int[] slots, bool[] skipGeo, int[] arrivalOffsetMs)
    {
        var sw = Stopwatch.StartNew(); // t = 0 at CAM2 arrival; CAM3/CAM4 frames are already in memory

        // STAGE 3: GetLatestFrame() for each camera = new Bitmap(latest) under the frame lock
        var frames = new Bitmap[cameraFrames.Length];
        for (int i = 0; i < frames.Length; i++)
            frames[i] = new Bitmap(cameraFrames[i]);

        // STAGE 4: parallel inference
        var results = new InspectionResult[frames.Length];
        var camMs = new long[frames.Length];
        Parallel.For(0, frames.Length, i =>
        {
            var s = Stopwatch.StartNew();
            results[i] = inspection.InspectMaskRCNN(frames[i], 2, skipGeo[i], slot: slots[i]);
            camMs[i] = s.ElapsedMilliseconds;
        });
        double latency = sw.Elapsed.TotalMilliseconds;

        for (int i = 0; i < frames.Length; i++)
            if (!results.Any(r => ReferenceEquals(r.OverlayImage, frames[i])))
                frames[i].Dispose();
        return (results, latency, camMs);
    }
}
#endif

#if !BASELINE
/// <summary>
/// New pipeline: the real TriggerService, fed by a simulated camera source that publishes each set's frames
/// in the factory arrival order (CAM4, CAM3 +34 ms, CAM2 +90 ms). Outputs go nowhere (no URLs configured).
/// </summary>
static class Pipeline
{
    public const string Name = "OPTIMISED (per-camera workers, early decision, opset-15 Mask R-CNN)";

    static SimulatedFrameSource? _source;
    static readonly object _gate = new();
    static TriggerResultEvent? _lastResult;
    static DateTime _lastResultAt;
    static CoilDecision? _lastDecision;
    static string _modelFile = "";

    public static double LastDecisionMs { get; private set; }
    /// <summary>CAM2 arrival -> complete result (with overlays) handed to the UI callback.</summary>
    public static double LastPostedMs { get; private set; }
    public static string? LastDecisionCoil { get; private set; }

    public static InspectionService Load(string assets, string cam1GeoMethod)
    {
        var yolo = new YoloContourDetector();
        yolo.LoadModel(Path.Combine(assets, "yolo11n_seg_contour.onnx"));
        OringMeasurement.SetCam2YoloDetector(yolo);
        OringMeasurement.LoadCam2Background(Path.Combine(assets, "background.bmp"));
        var inspection = new InspectionService(Path.Combine(assets, "maskrcnn_oring_combined.onnx"),
            scoreThreshold: 0.5f, useGpu: true, progress: null, modelName: "Model 2", cam1GeoMethod: cam1GeoMethod);
        _modelFile = inspection.ModelFile;

        var cfg = TriggerConfig.Load();
        cfg.CommunicationMode = "http";
        cfg.HttpOutputs = new HttpOutputConfig(); // no URLs: coil/READY writes fail fast, nothing leaves the PC
        CameraSlotConfig[] slotCfg =
        [
            new() { Slot = 1, DeviceIndex = 3, TriggerGroup = 2, SkipGeoMeasurement = false, TriggerDelayUs = 870000 },
            new() { Slot = 2, DeviceIndex = 1, TriggerGroup = 2, SkipGeoMeasurement = true, TriggerDelayUs = 890000 },
            new() { Slot = 3, DeviceIndex = 0, TriggerGroup = 2, SkipGeoMeasurement = true, TriggerDelayUs = 890000 },
        ];
        _source = new SimulatedFrameSource(4);
        var service = new TriggerService(new OutputCommunicationService(cfg), _source, inspection, cfg, slotCfg,
            r => { lock (_gate) { _lastResult = r; _lastResultAt = DateTime.Now; Monitor.PulseAll(_gate); } });
        service.CoilDecided += d => { lock (_gate) { _lastDecision = d; } };
        service.Start();
        return inspection;
    }

    public static string Describe() => $"TriggerService camera workers, Mask R-CNN file = {_modelFile}";

    public static void SelectModel(InspectionService s, string model) => s.SwitchModel(model);

    public static (InspectionResult[] Results, double LatencyMs, long[] CamMs) RunSet(
        InspectionService inspection, Bitmap[] cameraFrames, int[] slots, bool[] skipGeo, int[] arrivalOffsetMs)
    {
        lock (_gate) { _lastResult = null; _lastDecision = null; }

        // Publish in arrival order (smallest offset first) with the measured offsets.
        var order = Enumerable.Range(0, slots.Length).OrderBy(i => arrivalOffsetMs[i]).ToArray();
        var copies = cameraFrames.Select(ImagePrep.DeepCopy).ToArray(); // the source owns what it publishes
        var arrival = new DateTime[slots.Length];
        var t0 = Stopwatch.StartNew();
        foreach (int i in order)
        {
            while (t0.Elapsed.TotalMilliseconds < arrivalOffsetMs[i]) Thread.SpinWait(20);
            arrival[i] = _source!.Publish(slots[i], copies[i]);
        }
        DateTime cam2Arrival = arrival[Array.IndexOf(slots, 1)];

        TriggerResultEvent result;
        CoilDecision? decision;
        lock (_gate)
        {
            while (_lastResult == null)
                if (!Monitor.Wait(_gate, 10000)) throw new TimeoutException("no result from TriggerService");
            result = _lastResult;
            decision = _lastDecision;
        }

        var ordered = slots.Select(s => result.Results[Array.IndexOf(result.Slots, s)]).ToArray();
        var camMs = ordered.Select(r => r.TotalMs).ToArray();
        // All verdicts known = latest (frame arrival + inspection time), relative to CAM2 arrival.
        double allVerdicts = Enumerable.Range(0, slots.Length)
            .Max(i => (arrival[i] - cam2Arrival).TotalMilliseconds + ordered[i].TotalMs);
        LastDecisionMs = decision is CoilDecision d ? (d.DecidedAt - cam2Arrival).TotalMilliseconds : double.NaN;
        DateTime postedAt; lock (_gate) postedAt = _lastResultAt;
        LastPostedMs = (postedAt - cam2Arrival).TotalMilliseconds;
        LastDecisionCoil = decision?.Coil;

        Thread.Sleep(150); // idle gap before the next part
        return (ordered, allVerdicts, camMs);
    }
}

/// <summary>In-memory IFrameSource: frames are "delivered" by Publish().</summary>
sealed class SimulatedFrameSource(int slotCount) : IFrameSource
{
    private readonly object[] _locks = Enumerable.Range(0, slotCount).Select(_ => new object()).ToArray();
    private readonly Bitmap?[] _latest = new Bitmap?[slotCount];
    private readonly long[] _seq = new long[slotCount];
    private readonly DateTime[] _arrival = new DateTime[slotCount];

    public bool IsStreaming => true;
    public bool IsHardwareTrigger => true;

    public DateTime Publish(int slot, Bitmap frame)
    {
        lock (_locks[slot])
        {
            _latest[slot]?.Dispose();
            _latest[slot] = frame;
            _arrival[slot] = DateTime.Now;
            _seq[slot]++;
            Monitor.PulseAll(_locks[slot]);
            return _arrival[slot];
        }
    }

    public long GetFrameSequence(int slot) { lock (_locks[slot]) return _seq[slot]; }

    public CameraFrame? WaitForFrameAfter(int slot, long afterSequence, int timeoutMs)
    {
        var deadline = Environment.TickCount64 + timeoutMs;
        lock (_locks[slot])
        {
            while (_seq[slot] <= afterSequence || _latest[slot] == null)
            {
                long remaining = deadline - Environment.TickCount64;
                if (remaining <= 0) return null;
                Monitor.Wait(_locks[slot], (int)remaining);
            }
            return new CameraFrame(ImagePrep.DeepCopy(_latest[slot]!), _seq[slot], _arrival[slot], null);
        }
    }
}
#endif
