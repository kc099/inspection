using System.Collections.Generic;
using System.Drawing;

namespace RoboViz;

/// <summary>
/// Combined result from a single inspection pass (geometric + AI detection).
/// </summary>
public class InspectionResult
{
    public string Verdict { get; set; } = string.Empty;
    public string? ErrorMessage { get; set; }
    public List<string> FailReasons { get; set; } = [];

    /// <summary>True when the verdict was decided by the geometric check (Mask R-CNN result not used).</summary>
    public bool VerdictFromGeo { get; set; }

    /// <summary>Set when the geometric check was skipped (the ring is cut by the frame edge, so its contour cannot be
    /// measured): the Mask R-CNN result alone decides the verdict.</summary>
    public string? GeoSkippedReason { get; set; }

    /// <summary>Set when the measured ring is the OTHER part model than the one selected (wrong model button),
    /// e.g. "ring size = Model 1, but Model 2 is selected". The geometry was then judged with the limits of the model
    /// the ring matches (<see cref="JudgedWithModel"/>) instead of failing every part on the other model's limits.</summary>
    public string? ModelMismatch { get; set; }

    /// <summary>Part model whose geometry limits were applied (the selected one unless <see cref="ModelMismatch"/>).</summary>
    public string? JudgedWithModel { get; set; }

    // Geometric
    public GeometricResult? GeoResult { get; set; }
    public List<MetricEvalResult> MetricResults { get; set; } = [];

    // Mask R-CNN specific
    public bool HasDefect { get; set; }
    public List<Detection> Detections { get; set; } = [];
    public float TopScore { get; set; }
    public List<int> MaskPixelCounts { get; set; } = [];
    /// <summary>Detections at or above the score threshold whose mask is smaller than MinDefectAreaPx:
    /// not counted as defects, only drawn (dimmed) in the overlay.</summary>
    public List<Detection> IgnoredDetections { get; set; } = [];
    public List<int> IgnoredPixelCounts { get; set; } = [];
    /// <summary>The MinDefectAreaPx that was applied to this result (0 = off).</summary>
    public int MinDefectAreaPx { get; set; }

    // Timing
    public long TotalMs { get; set; }
    public long GeoMs { get; set; }
    public long PrepMs { get; set; }
    public long TensorMs { get; set; }
    public long InferenceMs { get; set; }
    public long OverlayMs { get; set; }

    public Bitmap? OverlayImage { get; set; }

    /// <summary>True when the inspection threw and this camera's verdict is the default PASS (see
    /// <see cref="PassAfterError"/>); <see cref="ErrorMessage"/> says what failed.</summary>
    public bool PassedAfterError { get; set; }

    /// <summary>
    /// Result for a camera whose inspection threw an exception: PASS, so the camera neither rejects the part nor holds
    /// it up; the other cameras' verdicts decide (user decision 2026-12-05). The error is kept in
    /// <see cref="ErrorMessage"/>, shown on the tile and written to runtime.log by the caller.
    /// </summary>
    public static InspectionResult PassAfterError(string message) => new()
    {
        Verdict = "PASS",
        ErrorMessage = message,
        PassedAfterError = true,
    };
}
