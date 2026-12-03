using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using Microsoft.ML.OnnxRuntime;
using Mat = OpenCvSharp.Mat;

namespace RoboViz;

/// <summary>
/// Full inspection pipeline using Mask R-CNN for all cameras.
///
/// Pipeline per frame:
///   CAM 1 (slot 0): Geometric measurement (Measure) ? threshold eval ? MaskRCNN
///   CAM 2 (slot 1): Geometric measurement (MeasureCam2) ? threshold eval ? MaskRCNN
///   CAM 3/4 (slot 2/3, SkipGeoMeasurement=true): Resize to 512×384 ? MaskRCNN directly
///   (geometry and Mask R-CNN of CAM 1/2 run concurrently; see Inspect)
///   Final verdict: REWORK / REJECT / PASS
/// </summary>
public class InspectionService : IDisposable
{
    private readonly MaskRCNNDetector _maskrcnn;
    private readonly float _scoreThreshold;

    /// <summary>
    /// Geometry limits and typical ring sizes of the selected part model AND of the other one ([0] = coil 3001 /
    /// CAM1, [1] = coil 3002 / CAM2). Replaced as one object on a model switch, so an inspection that runs during
    /// the switch never mixes the two models.
    /// </summary>
    private sealed record ModelLimits(
        string Selected, string Other,
        Dictionary<string, MetricThreshold>[] SelectedLimits,
        Dictionary<string, MetricThreshold>[] OtherLimits,
        RingReference?[] SelectedRings,
        RingReference?[] OtherRings);

    private volatile ModelLimits _limits;
    private long _lastMismatchLogTicks;

    public string ActiveProvider => _maskrcnn.ActiveProvider;
    /// <summary>Mask R-CNN ONNX file in use (Assets\maskrcnn_oring_combined.onnx).</summary>
    public string ModelFile => _maskrcnn.ModelFile;
    public string? GpuError => _maskrcnn.GpuError;
    public string CurrentModel => _limits.Selected;
    public Dictionary<string, MetricThreshold> CurrentThresholds => _limits.SelectedLimits[0];
    public Dictionary<string, MetricThreshold> ThresholdsCam3001 => _limits.SelectedLimits[0];
    public Dictionary<string, MetricThreshold> ThresholdsCam3002 => _limits.SelectedLimits[1];

    private readonly string _cam1GeoMethod;

    private volatile int _minDefectAreaPx;
    /// <summary>
    /// A Mask R-CNN detection counts as a defect only when its mask has at least this many pixels (value > 0.5,
    /// on the 512x384 model input). 0 = off. Read once per image, so it can be changed while the pipeline runs.
    /// </summary>
    public int MinDefectAreaPx
    {
        get => _minDefectAreaPx;
        set => _minDefectAreaPx = Math.Max(0, value);
    }

    public InspectionService(string maskrcnnModelPath, float scoreThreshold = 0.5f,
        bool useGpu = true, IProgress<string>? progress = null,
        string modelName = "Model 2", string cam1GeoMethod = "opencv")
    {
        _maskrcnn = new MaskRCNNDetector(maskrcnnModelPath, useGpu, progress);
        _scoreThreshold = scoreThreshold;
        _cam1GeoMethod = cam1GeoMethod;
        _limits = LoadLimits(modelName);
    }

    public void SwitchModel(string modelName, IProgress<string>? progress = null)
    {
        if (_limits.Selected == modelName) return;
        _limits = LoadLimits(modelName);
    }

    /// <summary>Limits (p5 / p95 columns) and typical ring size (mean column) of both part models, from
    /// Assets/model{1,2}_{3001,3002}_measurements_stats.csv.</summary>
    private static ModelLimits LoadLimits(string selected)
    {
        string assetsDir = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "Assets");
        string other = selected == "Model 1" ? "Model 2" : "Model 1";
        string Csv(string model, int coil) =>
            Path.Combine(assetsDir, $"{(model == "Model 1" ? "model1" : "model2")}_{coil}_measurements_stats.csv");

        return new ModelLimits(selected, other,
            [ThresholdConfig.LoadThresholdsFromCsv(Csv(selected, 3001)), ThresholdConfig.LoadThresholdsFromCsv(Csv(selected, 3002))],
            [ThresholdConfig.LoadThresholdsFromCsv(Csv(other, 3001)), ThresholdConfig.LoadThresholdsFromCsv(Csv(other, 3002))],
            [ThresholdConfig.LoadRingReferenceFromCsv(Csv(selected, 3001)), ThresholdConfig.LoadRingReferenceFromCsv(Csv(selected, 3002))],
            [ThresholdConfig.LoadRingReferenceFromCsv(Csv(other, 3001)), ThresholdConfig.LoadRingReferenceFromCsv(Csv(other, 3002))]);
    }

    /// <summary>
    /// Shared geometric measurement + threshold evaluation on the raw frame.
    /// Returns the partially filled result and the geo verdict. If the result is terminal
    /// (REWORK / REJECT), geoVerdict != "PASS" and <see cref="InspectionResult.VerdictFromGeo"/> is set.
    /// A ring cut by the frame edge is not measured: geoVerdict "PASS" with
    /// <see cref="InspectionResult.GeoSkippedReason"/> set, so Mask R-CNN decides.
    /// No overlay is drawn here - see <see cref="BuildOverlay"/>.
    /// A ring whose size is the OTHER part model (wrong model button) is judged with that model's limits and
    /// flagged in <see cref="InspectionResult.ModelMismatch"/>; with the selected model's limits every such part
    /// failed (Model 1 parts with Model 2 selected: REWORK "Inner Radius" on every CAM1 / CAM2 image).
    /// </summary>
    private InspectionResult RunGeoEvaluation(
        Bitmap rawImage, Stopwatch totalSw,
        ModelLimits limits, int triggerGroup,
        out string geoVerdict, int slot)
    {
        var geoSw = Stopwatch.StartNew();
        bool useYolo = UsesYoloGeometry(slot);
        GeometricResult? geoResult;
        if (useYolo)
        {
            geoResult = OringMeasurement.MeasureCam2(rawImage);
        }
        else
        {
            using var frame = ImagePrep.ToMat(rawImage);
            geoResult = OringMeasurement.Measure(frame);
        }
        Debug.WriteLine($"[Geo] slot={slot}, method={(useYolo ? "YOLO" : "OpenCV")}");
        long geoMs = geoSw.ElapsedMilliseconds;

        if (geoResult == null)
        {
            // Contour detection failed — component is cut, missing, or out of frame.
            // Fail-safe: REJECT so nothing slips through as PASS.
            geoVerdict = "REJECT";
            return new InspectionResult
            {
                Verdict = "REJECT",
                VerdictFromGeo = true,
                TotalMs = totalSw.ElapsedMilliseconds,
                GeoMs = geoMs,
                ErrorMessage = "Contour detection failed - component cut, missing, or out of frame",
                FailReasons = ["Contour detection failed"],
            };
        }

        // Outer contour touches the image boundary = the ring is cut by the frame edge. Its partial contour gives
        // meaningless radii / circularity, so geometry gives NO verdict and Mask R-CNN alone decides (PASS / REJECT).
        // Consequence: dimensional faults (rework metrics, thin wall, off-centre hole) are not checked on such a part.
        // (Until 2026-11-30 this was a REJECT.)
        // YOLO contours are traced on a coarse mask grid (cell index x cell size): a mask that reaches row / column 0
        // lies exactly on the top / left edge, but one that reaches the last row / column ends one cell short of the
        // bottom / right edge. So only the bottom / right margin grows by one cell (with 8 px only, rings cut by the
        // bottom edge counted as measurable; growing all four sides flagged uncut rings ~2 cells from the top edge).
        int farMargin = useYolo ? 8 + YoloContourDetector.CellSize(rawImage.Width, rawImage.Height) : 8;
        if (geoResult.OuterContour != null &&
            OringMeasurement.IsContourClipped(geoResult.OuterContour, rawImage.Width, rawImage.Height, 8, farMargin))
        {
            Debug.WriteLine($"[Geo] slot={slot}: ring cut at frame edge - geometry skipped, Mask R-CNN decides");
            geoVerdict = "PASS";
            return new InspectionResult
            {
                GeoMs = geoMs,
                GeoSkippedReason = "ring at frame edge - geometry not checked",
            };
        }

        double scale = ThresholdConfig.ComputeResolutionScale(rawImage.Width, rawImage.Height);
        var rawMetrics = geoResult.ToDictionary();
        var normedMetrics = ThresholdConfig.NormalizeMeasurements(rawMetrics, scale);

        int g = triggerGroup == 2 ? 1 : 0;
        var thresholds = limits.SelectedLimits[g];
        string judgedWith = limits.Selected;
        string? mismatch = null;
        if (limits.SelectedRings[g] is RingReference selRing && limits.OtherRings[g] is RingReference othRing &&
            ThresholdConfig.MatchesOtherModel(normedMetrics, selRing, othRing))
        {
            // Every geometry limit (radii, wall, circularity, ...) is model-specific: judge the ring with the limits
            // of the model it is, and report the mismatch, instead of failing every part on the wrong limits.
            thresholds = limits.OtherLimits[g];
            judgedWith = limits.Other;
            mismatch = $"ring size = {limits.Other}, but {limits.Selected} is selected";
            Debug.WriteLine($"[Geo] slot={slot}: MODEL MISMATCH - {mismatch} (inner {normedMetrics["inner_radius"]:F1}, " +
                            $"outer {normedMetrics["outer_radius"]:F1} px); judged with {limits.Other} limits");
            long now = Environment.TickCount64, last = Interlocked.Read(ref _lastMismatchLogTicks);
            if (now - last > 60_000 && Interlocked.CompareExchange(ref _lastMismatchLogTicks, now, last) == last)
                MaskRCNNDetector.LogDiag($"[Geo] MODEL MISMATCH (logged at most once a minute): CAM{slot + 1} {mismatch}; " +
                                         $"inner {normedMetrics["inner_radius"]:F1}, outer {normedMetrics["outer_radius"]:F1} px");
        }
        var (metricResults, verdict, failReasons) = ThresholdConfig.Evaluate(normedMetrics, thresholds);
        geoVerdict = verdict;

        var result = new InspectionResult
        {
            GeoResult = geoResult,
            MetricResults = metricResults,
            GeoMs = geoMs,
            ModelMismatch = mismatch,
            JudgedWithModel = judgedWith,
        };

        if (geoVerdict is "REWORK" or "REJECT")
        {
            result.Verdict = geoVerdict;
            result.VerdictFromGeo = true;
            result.FailReasons = failReasons;
            result.TotalMs = totalSw.ElapsedMilliseconds;
        }

        return result;
    }

    private bool UsesYoloGeometry(int slot) =>
        slot == 1 || (slot == 0 && string.Equals(_cam1GeoMethod, "yolo", StringComparison.OrdinalIgnoreCase));

    /// <summary>
    /// CAM2 (slot 1) frames are shrunk for Mask R-CNN with the training resize (OpenCV INTER_AREA): the sharper GDI+
    /// resize alone raised false alarms on good Model 1 CAM2 parts from 11 to 20 of 76. CAM1 keeps GDI+ (no CAM1
    /// verdict differed between the two on 154 good images); CAM3/CAM4 frames are 4x4 binned either way.
    /// </summary>
    private static bool UsesTrainingResize(int slot) => slot == 1;

    /// <summary>
    /// Run Mask R-CNN inspection on any camera and draw the result overlay.
    /// triggerGroup selects the per-camera threshold set (1 = coil 3001, 2 = coil 3002).
    /// skipGeo = true for side-view cameras that lack a visible hole for geometric measurement.
    /// slot identifies the display slot (0 = cam1, 1 = cam2) to select the geo method.
    /// </summary>
    public InspectionResult InspectMaskRCNN(Bitmap rawImage, int triggerGroup = 1, bool skipGeo = false, int slot = 0)
    {
        var result = Inspect(rawImage, triggerGroup, skipGeo, slot);
        BuildOverlay(result, rawImage, slot);
        result.TotalMs += result.OverlayMs;
        return result;
    }

    /// <summary>
    /// Compute the verdict only (no overlay - call <see cref="BuildOverlay"/> afterwards, off the
    /// time-critical path). Same decision logic as before:
    ///   geo cameras: geometry REWORK/REJECT is final; on geometry PASS the Mask R-CNN result decides
    ///   (also when the ring is cut by the frame edge and so cannot be measured).
    ///   skipGeo cameras: Mask R-CNN decides.
    /// For geo cameras the geometry (CPU, YOLO) and Mask R-CNN (GPU) run concurrently: Mask R-CNN does not
    /// use the geometry output, geometry only decides whether its result counts. When geometry fails, the
    /// speculative GPU run is cancelled so it stops competing with the other cameras.
    /// </summary>
    public InspectionResult Inspect(Bitmap rawImage, int triggerGroup = 1, bool skipGeo = false, int slot = 0)
    {
        var totalSw = Stopwatch.StartNew();

        if (skipGeo)
        {
            var prepSw = Stopwatch.StartNew();
            using var prepared = ImagePrep.PrepareMaskRcnnInput(rawImage, UsesTrainingResize(slot));
            var r = RunMaskRcnn(prepared, prepSw.ElapsedMilliseconds, null);
            r.TotalMs = totalSw.ElapsedMilliseconds;
            return r;
        }

        // GDI+ does not allow one Bitmap to be used from two threads, so the GPU task gets its own copy (~1 ms).
        var maskSource = ImagePrep.DeepCopy(rawImage);
        var speculative = new SpeculativeRun();
        var maskTask = Task.Run(() =>
        {
            try
            {
                var prepSw = Stopwatch.StartNew();
                using var prepared = ImagePrep.PrepareMaskRcnnInput(maskSource, UsesTrainingResize(slot));
                return (InspectionResult?)RunMaskRcnn(prepared, prepSw.ElapsedMilliseconds, speculative.Options);
            }
            catch (OnnxRuntimeException) when (speculative.WasCancelled)
            {
                // Expected: geometry already decided the verdict, so this speculative run was terminated on purpose.
                return null;
            }
            finally
            {
                maskSource.Dispose();
                speculative.Finish();
            }
        });

        InspectionResult geo;
        string geoVerdict;
        try
        {
            geo = RunGeoEvaluation(rawImage, totalSw, _limits, triggerGroup, out geoVerdict, slot);
        }
        catch
        {
            speculative.Cancel();
            ObserveInBackground(maskTask);
            throw;
        }

        if (geoVerdict != "PASS")
        {
            speculative.Cancel();
            ObserveInBackground(maskTask);
            geo.TotalMs = totalSw.ElapsedMilliseconds;
            return geo;
        }

        // Cancel() is never called on this path, so the task always yields a result.
        var mr = maskTask.GetAwaiter().GetResult()
                 ?? throw new InvalidOperationException("Mask R-CNN run was cancelled unexpectedly");
        geo.Detections = mr.Detections;
        geo.HasDefect = mr.HasDefect;
        geo.TopScore = mr.TopScore;
        geo.MaskPixelCounts = mr.MaskPixelCounts;
        geo.IgnoredDetections = mr.IgnoredDetections;
        geo.IgnoredPixelCounts = mr.IgnoredPixelCounts;
        geo.MinDefectAreaPx = mr.MinDefectAreaPx;
        geo.PrepMs = mr.PrepMs;
        geo.TensorMs = mr.TensorMs;
        geo.InferenceMs = mr.InferenceMs;
        geo.Verdict = mr.Verdict;
        geo.FailReasons = mr.FailReasons;
        geo.TotalMs = totalSw.ElapsedMilliseconds;
        return geo;
    }

    private InspectionResult RunMaskRcnn(Mat prepared, long prepMs, RunOptions? runOptions)
    {
        var result = new InspectionResult { PrepMs = prepMs };
        var detections = _maskrcnn.Detect(prepared, _scoreThreshold,
            out long tensorMs, out long inferenceMs, runOptions);

        result.TensorMs = tensorMs;
        result.InferenceMs = inferenceMs;

        // Mask area of every detection; ones below MinDefectAreaPx are kept aside (overlay only), not counted.
        int minArea = MinDefectAreaPx;
        result.MinDefectAreaPx = minArea;
        foreach (var det in detections)
        {
            var mask = det.Mask;
            int h = mask.GetLength(0), w = mask.GetLength(1), c = 0;
            for (int py = 0; py < h; py++)
                for (int px = 0; px < w; px++)
                    if (mask[py, px] > 0.5f) c++;
            if (c >= minArea)
            {
                result.Detections.Add(det);
                result.MaskPixelCounts.Add(c);
            }
            else
            {
                result.IgnoredDetections.Add(det);
                result.IgnoredPixelCounts.Add(c);
            }
        }
        result.HasDefect = result.Detections.Count > 0;
        result.TopScore = result.HasDefect ? result.Detections.Max(d => d.Score) : 0f;

        if (result.HasDefect)
        {
            result.Verdict = "REJECT";
            result.FailReasons = [$"Defect detected ({result.Detections.Count}, top: {result.TopScore:P0}, " +
                                  $"largest {result.MaskPixelCounts.Max()} px)"];
        }
        else
        {
            result.Verdict = "PASS";
        }
        return result;
    }

    /// <summary>
    /// Draw the result image for the UI (same images as before): geometry overlay for a geometry verdict,
    /// defect mask overlay on the 512x384 model input for a Mask R-CNN defect (red; patches ignored as smaller
    /// than MinDefectAreaPx in dim yellow), otherwise the raw frame.
    /// </summary>
    public void BuildOverlay(InspectionResult result, Bitmap rawImage, int slot)
    {
        var sw = Stopwatch.StartNew();
        if (result.VerdictFromGeo)
        {
            result.OverlayImage = result.GeoResult == null
                ? rawImage
                : UsesYoloGeometry(slot)
                    ? OringMeasurement.DrawContourOverlayCam2(rawImage, result.GeoResult)
                    : OringMeasurement.DrawGeometricOverlay(rawImage, result.GeoResult);
        }
        else if (result.HasDefect || result.IgnoredDetections.Count > 0)
        {
            using var prepared = ImagePrep.PrepareMaskRcnnInput(rawImage, UsesTrainingResize(slot));
            using var binned = OringMeasurement.MatToBitmap(prepared);
            result.OverlayImage = DrawDefectOverlay(binned, result.Detections, result.MaskPixelCounts,
                result.IgnoredDetections, result.IgnoredPixelCounts);
        }
        else
        {
            result.OverlayImage = rawImage;
        }
        result.OverlayMs = sw.ElapsedMilliseconds;
    }

    private static void ObserveInBackground(Task task) =>
        task.ContinueWith(t => _ = t.Exception,
            TaskContinuationOptions.OnlyOnFaulted | TaskContinuationOptions.ExecuteSynchronously);

    /// <summary>
    /// Owns the RunOptions of a speculative Mask R-CNN run so it can be cancelled from the geometry thread
    /// without racing the disposal that happens when the run ends.
    /// </summary>
    private sealed class SpeculativeRun
    {
        private readonly object _lock = new();
        private bool _finished;
        private volatile bool _cancelled;
        public RunOptions Options { get; } = new();

        /// <summary>True once Cancel() actually terminated a run that was still in flight.</summary>
        public bool WasCancelled => _cancelled;

        public void Cancel()
        {
            lock (_lock)
            {
                if (_finished) return;
                _cancelled = true; // set before Terminate so the task's exception filter sees it
                Options.Terminate = true;
            }
        }

        public void Finish()
        {
            lock (_lock)
            {
                _finished = true;
                Options.Dispose();
            }
        }
    }

    /// <summary>Counted defects tinted red, labelled "score area px"; ignored (too small) patches tinted dim
    /// yellow, labelled "score area px small".</summary>
    private static Bitmap DrawDefectOverlay(Bitmap image, List<Detection> detections, List<int> areas,
        List<Detection> ignored, List<int> ignoredAreas)
    {
        var overlay = new Bitmap(image);
        int w = overlay.Width;
        int h = overlay.Height;

        var rect = new Rectangle(0, 0, w, h);
        var bmpData = overlay.LockBits(rect, ImageLockMode.ReadWrite,
            System.Drawing.Imaging.PixelFormat.Format24bppRgb);
        try
        {
            int stride = bmpData.Stride;
            byte[] pixels = new byte[stride * h];
            Marshal.Copy(bmpData.Scan0, pixels, 0, pixels.Length);

            // BGR tint: red for counted defects, dim yellow for ignored small patches
            void Tint(Detection det, double b, double gr, double r, double a)
            {
                int maskH = Math.Min(det.Mask.GetLength(0), h);
                int maskW = Math.Min(det.Mask.GetLength(1), w);

                for (int y = 0; y < maskH; y++)
                {
                    int rowOffset = y * stride;
                    for (int x = 0; x < maskW; x++)
                    {
                        if (det.Mask[y, x] > 0.5f)
                        {
                            int idx = rowOffset + x * 3;
                            pixels[idx] = (byte)Math.Min(pixels[idx] * (1 - a) + b * a, 255);
                            pixels[idx + 1] = (byte)Math.Min(pixels[idx + 1] * (1 - a) + gr * a, 255);
                            pixels[idx + 2] = (byte)Math.Min(pixels[idx + 2] * (1 - a) + r * a, 255);
                        }
                    }
                }
            }
            foreach (var det in ignored) Tint(det, 0, 200, 255, 0.25);
            foreach (var det in detections) Tint(det, 0, 0, 255, 0.4);

            Marshal.Copy(pixels, 0, bmpData.Scan0, pixels.Length);
        }
        finally
        {
            overlay.UnlockBits(bmpData);
        }

        using (var g = Graphics.FromImage(overlay))
        {
            using var font = new Font("Segoe UI", 14, System.Drawing.FontStyle.Bold);
            using var small = new Font("Segoe UI", 10, System.Drawing.FontStyle.Regular);
            for (int i = 0; i < ignored.Count; i++)
            {
                var det = ignored[i];
                string label = $"{det.Score:P0} {ignoredAreas[i]}px small";
                g.DrawString(label, small, System.Drawing.Brushes.Khaki, (det.X1 + det.X2) / 2 - 30, (det.Y1 + det.Y2) / 2 - 8);
            }
            for (int i = 0; i < detections.Count; i++)
            {
                var det = detections[i];
                string label = $"{det.Score:P0} {areas[i]}px";
                float cx = (det.X1 + det.X2) / 2;
                float cy = (det.Y1 + det.Y2) / 2;
                g.DrawString(label, font, System.Drawing.Brushes.White, cx - 20, cy - 10);
            }
        }

        return overlay;
    }

    public static BitmapSource BitmapToBitmapSource(Bitmap bmp)
    {
        var bmpData = bmp.LockBits(
            new Rectangle(0, 0, bmp.Width, bmp.Height),
            ImageLockMode.ReadOnly,
            System.Drawing.Imaging.PixelFormat.Format24bppRgb);

        var source = BitmapSource.Create(
            bmp.Width, bmp.Height,
            96, 96,
            PixelFormats.Bgr24,
            null,
            bmpData.Scan0,
            bmpData.Stride * bmp.Height,
            bmpData.Stride);

        bmp.UnlockBits(bmpData);
        source.Freeze();
        return source;
    }

    public void Dispose()
    {
        _maskrcnn?.Dispose();
    }
}
