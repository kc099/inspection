using System.IO;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.Text;
using RoboViz;

// ─────────────────────────────────────────────────────────────────────────────
// RoboViz trigger-group-2 benchmark (CAM2 top view + CAM3/CAM4 side views).
//
// Usage:
//   RoboViz.Bench --root <Training_Data dir> --model model1|model2 [--sets 40] [--warmup 5] [--out results.csv]
//   RoboViz.Bench --data <dir containing cam2, cam3, cam4 folders, e.g. E:\SE_data\Model_1> [--sets ...]
//
// Each "set" is one part: one CAM2 frame + one CAM3 frame + one CAM4 frame.
// Frames are loaded (outside the timed region) as 8-bit mono bitmaps, which is what the
// Hikrobot SDK's ToBitmap() yields, so disk I/O is excluded. Camera arrival order is simulated from the factory collection
// log (CAM4 arrives ~90 ms and CAM3 ~56 ms before CAM2). Latency is measured from CAM2
// arrival (the moment the current pipeline starts) to "all verdicts known".
// ─────────────────────────────────────────────────────────────────────────────

var opts = Args.Parse(args);
var baseDir = AppContext.BaseDirectory;
string assets = Path.Combine(baseDir, "Assets");

Console.WriteLine($"Variant      : {Pipeline.Name}");
Console.WriteLine($"Process      : {(Environment.Is64BitProcess ? "x64" : "x86")}, {Environment.ProcessorCount} logical CPUs, " +
                  $"{(Debugger.IsAttached ? "debugger attached" : "no debugger")}");

// ── Model loading (mirrors MainWindow.Window_Loaded) ─────────────────────────
var swLoad = Stopwatch.StartNew();
var trigCfg = TriggerConfig.Load();
var inspection = Pipeline.Load(assets, trigCfg.Cam1GeoMethod);
Console.WriteLine($"Models loaded in {swLoad.ElapsedMilliseconds} ms, Mask R-CNN provider = {inspection.ActiveProvider}");
Console.WriteLine($"Pipeline     : {Pipeline.Describe()}");

// ── Frame loading ────────────────────────────────────────────────────────────
// Factory collector files carry a trigger key (T2_yyyyMMdd_HHmmss_fff_setNo) that is identical for the
// three views of one part: *_CAMn_<key>.bmp. Those become "matched" parts.
var keyRx = new System.Text.RegularExpressions.Regex(@"_CAM\d_(T\d_\d{8}_\d{6}_\d{3}_\d+)\.bmp$", System.Text.RegularExpressions.RegexOptions.IgnoreCase);
var partSets = new List<(string Kind, string[] Paths)>();

if (opts.Data != null)
{
    // --data <dir>\cam2|cam3|cam4\** : every .bmp below each camera folder (duplicates by file name ignored).
    // Matched parts first; the remaining single-camera captures are combined into "synthetic" parts by
    // sorted order - valid for timing and per-image verdict comparison, but not the same physical part.
    List<string> CamFiles(string cam) =>
        Directory.GetFiles(Path.Combine(opts.Data, cam), "*.bmp", SearchOption.AllDirectories)
            .GroupBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase).Select(g => g.OrderBy(p => p.Length).First())
            .OrderBy(Path.GetFileName, StringComparer.OrdinalIgnoreCase).ToList();
    var files = new[] { "cam2", "cam3", "cam4" }.Select(CamFiles).ToArray();
    var byKey = files.Select(fs => fs.Select(f => (f, m: keyRx.Match(f))).Where(x => x.m.Success)
        .ToDictionary(x => x.m.Groups[1].Value, x => x.f)).ToArray();
    var matchedKeys = byKey[0].Keys.Intersect(byKey[1].Keys).Intersect(byKey[2].Keys).OrderBy(k => k).ToList();
    foreach (var k in matchedKeys)
        partSets.Add(("matched", [byKey[0][k], byKey[1][k], byKey[2][k]]));
    var used = new HashSet<string>(partSets.SelectMany(p => p.Paths), StringComparer.OrdinalIgnoreCase);
    var rest = files.Select(fs => fs.Where(f => !used.Contains(f)).ToList()).ToArray();
    int nSynth = rest.Min(r => r.Count);
    for (int i = 0; i < nSynth; i++)
        partSets.Add(("synthetic", [rest[0][i], rest[1][i], rest[2][i]]));
    Console.WriteLine($"Frames       : {opts.Data}: cam2/3/4 = {files[0].Count}/{files[1].Count}/{files[2].Count} images -> " +
                      $"{matchedKeys.Count} matched parts + {nSynth} synthetic sets (left over: {string.Join("/", rest.Select(r => r.Count - nSynth))})");
}
else
{
    // --root <Training_Data> --model <folder>: <root>\CAM2|CAM3|CAM4\<model folder>\*_CAMn_<key>.bmp
    Dictionary<string, string> Keys(string cam) =>
        Directory.GetDirectories(Path.Combine(opts.Root!, cam))
            .Where(d => string.Equals(Path.GetFileName(d), opts.ModelFolder, StringComparison.OrdinalIgnoreCase))
            .SelectMany(d => Directory.GetFiles(d, "*.bmp"))
            .Select(f => (f, m: keyRx.Match(f))).Where(x => x.m.Success)
            .ToDictionary(x => x.m.Groups[1].Value, x => x.f);
    var k2 = Keys("CAM2"); var k3 = Keys("CAM3"); var k4 = Keys("CAM4");
    foreach (var k in k2.Keys.Intersect(k3.Keys).Intersect(k4.Keys).OrderBy(k => k))
        partSets.Add(("matched", [k2[k], k3[k], k4[k]]));
    Console.WriteLine($"Frames       : {opts.ModelFolder}: {partSets.Count} complete CAM2+CAM3+CAM4 sets");
}
int total = Math.Min(opts.Sets + opts.Warmup, partSets.Count);
Console.WriteLine($"Using        : {total} sets ({opts.Warmup} warm-up), thresholds = {opts.ModelName}");
Pipeline.SelectModel(inspection, opts.ModelName);

// Camera slots exactly as configured in the factory (slot 1 = CAM2, slots 2/3 = CAM3/4 side views)
int[] slots = [1, 2, 3];
bool[] skipGeo = [false, true, true];
int[] arrivalOffsetMs = [90, 34, 0]; // CAM2, CAM3, CAM4 arrival relative to CAM4 (factory collection log medians)
if (Environment.GetEnvironmentVariable("BENCH_OFFSETS") is { Length: > 0 } offs) // e.g. "450,220,0" to study contention
    arrivalOffsetMs = offs.Split(',').Select(int.Parse).ToArray();

var latencies = new List<double>();
// Part processing time = first frame of the part arrives -> all 3 verdicts known.
// CAM2 arrives (CAM2 offset - earliest offset) ms after the first frame, and the latencies above are from CAM2 arrival.
double cam2AfterFirstMs = arrivalOffsetMs[0] - arrivalOffsetMs.Min();
var fromFirst = new List<double>();
var postedFromFirst = new List<double>(); // first frame arrival -> full result (overlays drawn) handed to the UI
var fromFirstByClass = new Dictionary<string, List<double>>
{
    ["good (all PASS)"] = [], ["  matched parts"] = [], ["  synthetic sets"] = [], ["reject/rework"] = [],
};
var setCsv = new StringBuilder("set,kind,cam2_file,cam2,cam3,cam4,first_frame_to_all_verdicts_ms,cam2_arrival_to_all_verdicts_ms,cam2_arrival_to_decision_ms\n");
var decisions = new List<double>();
var decisionCoils = new Dictionary<string, int>();
var csv = new StringBuilder();
csv.AppendLine("set,cam,file,verdict,geo_ms,infer_ms,cam_total_ms,outer_r,inner_r,center_dist,ecc_pct,circ_outer,circ_inner,n_det,top_score,mask_px,fail_reasons");
var perCam = new List<long>[3] { [], [], [] };
var geoMs = new List<long>(); var inferMs = new List<long>[3] { [], [], [] };

for (int s = 0; s < total; s++)
{
    bool warm = s < opts.Warmup;
    string[] paths = partSets[s].Paths;
    string kind = partSets[s].Kind;
    var frames = paths.Select(LoadMono).ToArray();
    var (results, latencyMs, camMs) = Pipeline.RunSet(inspection, frames, slots, skipGeo, arrivalOffsetMs);

    if (warm) { r0Dispose(results, frames); foreach (var f in frames) f.Dispose(); continue; }
    latencies.Add(latencyMs);
#if BASELINE
    decisions.Add(latencyMs); // the old pipeline decides the coil only after all three verdicts
#else
    decisions.Add(Pipeline.LastDecisionMs);
    postedFromFirst.Add(Pipeline.LastPostedMs + cam2AfterFirstMs);
    var coil = Pipeline.LastDecisionCoil ?? "none";
    decisionCoils[coil] = decisionCoils.GetValueOrDefault(coil) + 1;
#endif
    double partMs = latencyMs + cam2AfterFirstMs;
    fromFirst.Add(partMs);
    bool good = results.All(r => r.Verdict == "PASS");
    fromFirstByClass[good ? "good (all PASS)" : "reject/rework"].Add(partMs);
    if (good) fromFirstByClass[kind == "matched" ? "  matched parts" : "  synthetic sets"].Add(partMs);
    setCsv.AppendLine(string.Join(",", s, kind, Path.GetFileName(paths[0]), results[0].Verdict, results[1].Verdict, results[2].Verdict,
        partMs.ToString("F1", CultureInfo.InvariantCulture), latencyMs.ToString("F1", CultureInfo.InvariantCulture),
        decisions[^1].ToString("F1", CultureInfo.InvariantCulture)));
    for (int c = 0; c < 3; c++)
    {
        var r = results[c];
        perCam[c].Add(camMs[c]);
        inferMs[c].Add(r.InferenceMs);
        if (c == 0) geoMs.Add(r.GeoMs);
        var g = r.GeoResult;
        csv.AppendLine(string.Join(",",
            s, $"CAM{slots[c] + 1}", Path.GetFileName(paths[c]), r.Verdict, r.GeoMs, r.InferenceMs, camMs[c],
            F(g?.OuterRadius), F(g?.InnerRadius), F(g?.CenterDist), F(g?.EccentricityPct),
            F(g?.CircularityOuter), F(g?.CircularityInner),
            r.Detections.Count, r.TopScore.ToString("F4", CultureInfo.InvariantCulture),
            string.Join(";", r.MaskPixelCounts),
            "\"" + string.Join(" | ", r.FailReasons).Replace("\"", "'") + "\""));
    }
    r0Dispose(results, frames);
    foreach (var f in frames) f.Dispose();
}

File.WriteAllText(opts.Out, csv.ToString());
File.WriteAllText(Path.ChangeExtension(opts.Out, null) + "_parts.csv", setCsv.ToString());

// ── Report ───────────────────────────────────────────────────────────────────
Console.WriteLine();
string Line(List<double> v) => v.Count == 0 ? "no parts"
    : $"n={v.Count,3} | mean {v.Average():F1} ms | median {Pct(v, 50):F1} | p90 {Pct(v, 90):F1} | p95 {Pct(v, 95):F1} | p99 {Pct(v, 99):F1} | max {v.Max():F1}";
Console.WriteLine($"PART PROCESSING TIME (first frame of the part arrives -> all 3 verdicts known; CAM2 arrives {cam2AfterFirstMs} ms after the first frame):");
Console.WriteLine($"  all parts          : {Line(fromFirst)}");
#if BASELINE
// The old pipeline draws overlays inside InspectMaskRCNN, so its verdict time already includes them.
postedFromFirst.AddRange(fromFirst);
#endif
Console.WriteLine($"  result to UI (overlays drawn): {Line(postedFromFirst)}");
foreach (var (cls, v) in fromFirstByClass)
    Console.WriteLine($"  {cls,-19}: {Line(v)}");
Console.WriteLine();
Console.WriteLine($"Group-2, {latencies.Count} sets, times measured from CAM2 frame arrival:");
Console.WriteLine($"  all 3 verdicts known : mean {latencies.Average():F1} ms | median {Pct(latencies, 50):F1} | p90 {Pct(latencies, 90):F1} | max {latencies.Max():F1}");
Console.WriteLine($"  coil decision made   : mean {decisions.Average():F1} ms | median {Pct(decisions, 50):F1} | p90 {Pct(decisions, 90):F1} | max {decisions.Max():F1}" +
                  (decisionCoils.Count > 0 ? "  [" + string.Join(", ", decisionCoils.Select(kv => $"{kv.Key}: {kv.Value}")) + "]" : ""));
for (int c = 0; c < 3; c++)
{
    var t = perCam[c].Select(x => (double)x).ToList();
    var inf = inferMs[c].Where(x => x > 0).Select(x => (double)x).ToList();
    Console.WriteLine($"  CAM{slots[c] + 1}: total median {Pct(t, 50):F0} ms (max {t.Max():F0})" +
        (inf.Count > 0 ? $", Mask R-CNN median {Pct(inf, 50):F0} ms (ran on {inf.Count}/{t.Count})" : ", Mask R-CNN skipped") +
        (c == 0 ? $", geo median {Pct(geoMs.Select(x => (double)x).ToList(), 50):F0} ms" : ""));
}
Console.WriteLine($"Results written to {Path.GetFullPath(opts.Out)}");
return 0;

static void r0Dispose(InspectionResult[] results, Bitmap[] frames)
{
    foreach (var r in results)
        if (r.OverlayImage != null && !frames.Contains(r.OverlayImage))
            r.OverlayImage.Dispose();
}

static string F(double? v) => v.HasValue ? v.Value.ToString("F3", CultureInfo.InvariantCulture) : "";

static double Pct(List<double> v, double p)
{
    var s = v.OrderBy(x => x).ToList();
    if (s.Count == 0) return 0;
    double idx = (p / 100.0) * (s.Count - 1);
    int lo = (int)Math.Floor(idx), hi = (int)Math.Ceiling(idx);
    return s[lo] + (s[hi] - s[lo]) * (idx - lo);
}

static Bitmap LoadMono(string path)
{
    // Decode fully into memory (no file lock), keeping the 8bpp indexed format the camera SDK produces.
    using var fs = File.OpenRead(path);
    using var tmp = new Bitmap(fs);
    return tmp.Clone(new Rectangle(0, 0, tmp.Width, tmp.Height), tmp.PixelFormat);
}

sealed record Args(string? Root, string? Data, string ModelFolder, int Sets, int Warmup, string Out)
{
    /// <summary>Threshold set: "Model 1" if the model folder / data folder name contains a 1, else "Model 2".</summary>
    public string ModelName => (Data != null ? Path.GetFileName(Path.TrimEndingDirectorySeparator(Data)) : ModelFolder).Contains('1')
        ? "Model 1" : "Model 2";

    public static Args Parse(string[] a)
    {
        string? Get(string k, string? d = null)
        {
            int i = Array.IndexOf(a, k);
            return i >= 0 && i + 1 < a.Length ? a[i + 1] : d;
        }
        var root = Get("--root"); var data = Get("--data");
        if (root == null && data == null)
            throw new ArgumentException("use --root <Training_Data> --model <folder>  or  --data <dir with cam2/cam3/cam4>");
        return new Args(root, data, Get("--model", "model2")!,
            int.Parse(Get("--sets", "40")!), int.Parse(Get("--warmup", "5")!), Get("--out", "bench_results.csv")!);
    }
}
