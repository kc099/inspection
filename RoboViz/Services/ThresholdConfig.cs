using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text.Json;

namespace RoboViz;

/// <summary>
/// Threshold-based evaluation for o-ring geometric metrics.
/// Port of _evaluate() and threshold loading from inspection_gui.py.
/// </summary>
public static class ThresholdConfig
{
    public static readonly MetricDef[] MetricDefs =
    [
        new("outer_radius",      "Outer Radius",     "px", "range", 1, "rework"),
        new("inner_radius",      "Inner Radius",     "px", "range", 1, "rework"),
        new("circularity_outer", "Outer Circularity", "",  "min",   3, "rework"),
        new("circularity_inner", "Inner Circularity", "",  "min",   3, "rework"),
        new("center_dist",       "Center Distance",  "px", "max",   1, "reject"),
        new("eccentricity_pct",  "Eccentricity",     "%",  "max",   2, "reject"),
        // Thinnest point of the ring wall. Below the limit material is missing (broken edge, cut): REJECT, and it
        // wins over rework metrics - a broken edge also lowers circularity, which alone would say REWORK.
        new("min_wall",          "Min Wall",         "px", "min",   1, "reject", OverridesRework: true),
    ];

    private static readonly int ReferenceResolution = 2448;

    /// <summary>
    /// Load tuned thresholds from a JSON file.
    /// Only loads the metrics we use.
    /// </summary>
    public static Dictionary<string, MetricThreshold> LoadThresholds(string jsonPath)
    {
        var usedKeys = new HashSet<string>(MetricDefs.Select(m => m.Key));
        var thresholds = new Dictionary<string, MetricThreshold>();

        if (!File.Exists(jsonPath))
            return GetDefaultThresholds();

        string json = File.ReadAllText(jsonPath);
        using var doc = JsonDocument.Parse(json);

        foreach (var prop in doc.RootElement.EnumerateObject())
        {
            if (!usedKeys.Contains(prop.Name)) continue;
            double lo = prop.Value.GetProperty("lo").GetDouble();
            double hi = prop.Value.GetProperty("hi").GetDouble();
            thresholds[prop.Name] = new MetricThreshold(lo, hi);
        }

        // Fill any missing with defaults
        var defaults = GetDefaultThresholds();
        foreach (var key in usedKeys)
        {
            if (!thresholds.ContainsKey(key))
                thresholds[key] = defaults[key];
        }

        // Widen reject thresholds by 10% (matches Python logic)
        WidenRejectThresholds(thresholds);

        return thresholds;
    }

    /// <summary>
    /// Load thresholds from a CSV measurement stats file.
    /// Uses p5 as lo and p95 as hi for the 6 display metrics.
    /// CSV columns: metric,mean,std,min,max,p5,p95,n
    /// </summary>
    public static Dictionary<string, MetricThreshold> LoadThresholdsFromCsv(string csvPath)
    {
        var usedKeys = new HashSet<string>(MetricDefs.Select(m => m.Key));
        var thresholds = new Dictionary<string, MetricThreshold>();

        if (!File.Exists(csvPath))
            return GetDefaultThresholds();

        var lines = File.ReadAllLines(csvPath);
        foreach (var line in lines.Skip(1)) // skip header
        {
            var parts = line.Split(',');
            if (parts.Length < 7) continue;

            string metric = parts[0].Trim();
            if (!usedKeys.Contains(metric)) continue;

            if (!double.TryParse(parts[5], out double p5) ||
                !double.TryParse(parts[6], out double p95))
                continue;

            var def = MetricDefs.FirstOrDefault(d => d.Key == metric);
            if (def == null) continue;

            double lo, hi;
            if (def.ThreshType == "max")
            {
                lo = 0;
                hi = p95;
            }
            else if (def.ThreshType == "min")
            {
                lo = p5;
                hi = 9999;
            }
            else // range
            {
                lo = p5;
                hi = p95;
            }

            thresholds[metric] = new MetricThreshold(Math.Round(lo, 4), Math.Round(hi, 4));
        }

        // Fill missing with defaults
        var defaults = GetDefaultThresholds();
        foreach (var key in usedKeys)
        {
            if (!thresholds.ContainsKey(key))
                thresholds[key] = defaults[key];
        }

        // Widen reject thresholds by 10%
        WidenRejectThresholds(thresholds);

        return thresholds;
    }

    /// <summary>
    /// Typical ring size of a part model on one camera: the "mean" column of the outer_radius and inner_radius rows
    /// of a measurement stats CSV (the good images its limits were made from). Used to notice that the ring under
    /// the camera is the OTHER part model (wrong model button). Null when the file or one of the rows is missing.
    /// </summary>
    public static RingReference? LoadRingReferenceFromCsv(string csvPath)
    {
        if (!File.Exists(csvPath)) return null;
        double? outer = null, inner = null;
        foreach (var line in File.ReadAllLines(csvPath).Skip(1))
        {
            var parts = line.Split(',');
            if (parts.Length < 2) continue;
            if (!double.TryParse(parts[1], System.Globalization.NumberStyles.Float,
                    System.Globalization.CultureInfo.InvariantCulture, out double mean)) continue;
            switch (parts[0].Trim().TrimStart('\uFEFF'))
            {
                case "outer_radius": outer = mean; break;
                case "inner_radius": inner = mean; break;
            }
        }
        return outer is double o && inner is double i ? new RingReference(o, i) : null;
    }

    /// <summary>
    /// True when the measured ring is the OTHER part model: its inner radius lies within half the gap between the two
    /// models' typical inner radii of <paramref name="other"/>'s typical inner radius.
    /// The hole decides because it separates the models cleanly: on all 1528 CAM1/CAM2 images checked on 2026-12-03
    /// (E:\StandardElastomersData + the 12-01 session) Model 1 holes are at most 361 px (CAM1) / 346 px (CAM2) and
    /// Model 2 holes at least 397 / 379 px, against a band edge of ~381 / ~365 px. The outer radius is NOT used: it
    /// overlaps between the models on CAM1 (12-01 Model 2 parts measured 676-685 px, Model 1 parts up to 692 px, cut
    /// rings up to 713 px). A part of the selected model would need a hole ~30 px (half the gap) off its typical size
    /// to be taken for the other model; a failed hole contour (tiny or huge radius) is outside the band and is not
    /// taken for a model change.
    /// </summary>
    public static bool MatchesOtherModel(Dictionary<string, double> normedValues, RingReference selected, RingReference other)
    {
        if (!normedValues.TryGetValue("inner_radius", out double inner)) return false;
        double halfGap = Math.Abs(other.InnerRadius - selected.InnerRadius) / 2.0;
        return halfGap > 0 && Math.Abs(inner - other.InnerRadius) < halfGap;
    }

    private static void WidenRejectThresholds(Dictionary<string, MetricThreshold> thresholds)
    {
        // min_wall is not part of inspection_gui.py: its CSV value (p5 column) is already the limit (thinnest good
        // part minus one 16 px mask cell), so it is not widened.
        var rejectKeys = MetricDefs.Where(m => m.VerdictCategory == "reject" && m.Key != "min_wall").Select(m => m.Key).ToHashSet();
        foreach (var key in rejectKeys)
        {
            if (!thresholds.TryGetValue(key, out var t)) continue;
            double lo = t.Lo > 0 ? Math.Round(t.Lo * 0.9, 4) : t.Lo;
            double hi = t.Hi < 9999 ? Math.Round(t.Hi * 1.1, 4) : t.Hi;
            thresholds[key] = new MetricThreshold(lo, hi);
        }
    }

    public static Dictionary<string, MetricThreshold> GetDefaultThresholds() => new()
    {
        ["outer_radius"]      = new(650.0, 680.0),
        ["inner_radius"]      = new(375.0, 400.0),
        ["center_dist"]       = new(0.0, 35.0),
        ["eccentricity_pct"]  = new(0.0, 6.0),
        ["circularity_outer"] = new(0.75, 1.0),
        ["circularity_inner"] = new(0.75, 1.0),
        // no limit unless the stats CSV has a min_wall row (thickness depends on the part model)
        ["min_wall"]          = new(0.0, 9999.0),
    };

    /// <summary>
    /// Compute resolution scale factor for normalizing measurements.
    /// Linear metrics are divided by this scale.
    /// </summary>
    public static double ComputeResolutionScale(int imgW, int imgH)
    {
        int cur = Math.Max(imgW, imgH);
        return (double)cur / ReferenceResolution;
    }

    /// <summary>
    /// Normalize linear metrics by resolution scale.
    /// circularity and eccentricity are dimensionless — not scaled.
    /// </summary>
    public static Dictionary<string, double> NormalizeMeasurements(Dictionary<string, double> raw, double scale)
    {
        if (Math.Abs(scale - 1.0) < 1e-6) return raw;

        var normed = new Dictionary<string, double>(raw);
        // Only linear metrics are scaled (matches METRIC_SCALE_TYPE in Python)
        string[] linearKeys = ["outer_radius", "inner_radius", "center_dist", "min_wall"];
        foreach (var key in linearKeys)
        {
            if (normed.ContainsKey(key))
                normed[key] = normed[key] / scale;
        }
        return normed;
    }

    /// <summary>
    /// Evaluate all 6 metrics against thresholds.
    /// Returns per-metric pass/fail and overall verdict.
    /// </summary>
    public static (List<MetricEvalResult> Results, string Verdict, List<string> FailReasons)
        Evaluate(Dictionary<string, double> normedValues, Dictionary<string, MetricThreshold> thresholds)
    {
        var results = new List<MetricEvalResult>();
        var reworkFails = new List<string>();
        var rejectFails = new List<string>();
        var overrideFails = new List<string>();

        foreach (var def in MetricDefs)
        {
            if (!normedValues.TryGetValue(def.Key, out double val)) continue;
            if (!thresholds.TryGetValue(def.Key, out var t)) continue;

            bool passed = true;

            // Special cases matching Python logic
            if (def.Key == "outer_radius")
            {
                if (val > t.Hi) passed = false;
            }
            else if (def.Key == "inner_radius")
            {
                if (val < t.Lo) passed = false;
            }
            else
            {
                if (def.ThreshType is "range" or "min" && val < t.Lo) passed = false;
                if (def.ThreshType is "range" or "max" && val > t.Hi) passed = false;
            }

            results.Add(new MetricEvalResult(
                def.Key, def.DisplayName, def.Unit,
                val, t.Lo, t.Hi, passed, def.VerdictCategory, def.Decimals));

            if (!passed)
            {
                if (def.OverridesRework)
                    overrideFails.Add(def.DisplayName);
                else if (def.VerdictCategory == "rework")
                    reworkFails.Add(def.DisplayName);
                else
                    rejectFails.Add(def.DisplayName);
            }
        }

        // Priority: a thin wall (missing material) is REJECT whatever else fails; then rework; then reject
        string verdict;
        var failReasons = new List<string>();
        if (overrideFails.Count > 0)
        {
            verdict = "REJECT";
            failReasons = [.. overrideFails, .. rejectFails, .. reworkFails];
        }
        else if (reworkFails.Count > 0)
        {
            verdict = "REWORK";
            failReasons = reworkFails;
        }
        else if (rejectFails.Count > 0)
        {
            verdict = "REJECT";
            failReasons = rejectFails;
        }
        else
        {
            verdict = "PASS";
        }

        return (results, verdict, failReasons);
    }
}

/// <summary>Typical outer / inner ring radius (px, at the 2448 px reference resolution) of one part model on one camera.</summary>
public record RingReference(double OuterRadius, double InnerRadius);
