using System.Collections.Generic;
using System.Drawing;
using OpenCvSharp;

namespace RoboViz;

/// <summary>
/// Geometric measurement results for an o-ring image.
/// </summary>
public class GeometricResult
{
    public double OuterRadius { get; set; }
    public double InnerRadius { get; set; }
    public double CenterDist { get; set; }
    public double EccentricityPct { get; set; }
    public double CircularityOuter { get; set; }
    public double CircularityInner { get; set; }
    public PointF OuterCenter { get; set; }
    public PointF InnerCenter { get; set; }

    /// <summary>Raw outer contour points (cam2 only, null for cam1).</summary>
    public OpenCvSharp.Point[]? OuterContour { get; set; }

    /// <summary>Raw inner (hole) contour points (cam2 only, null for cam1).</summary>
    public OpenCvSharp.Point[]? InnerContour { get; set; }

    /// <summary>
    /// Thinnest point of the ring wall (px): shortest distance between the hole outline and the outer outline.
    /// Material broken off either edge makes it smaller. Null when no contours are available.
    /// </summary>
    public double? MinWall { get; set; }

    public Dictionary<string, double> ToDictionary()
    {
        var d = new Dictionary<string, double>
        {
            ["outer_radius"] = OuterRadius,
            ["inner_radius"] = InnerRadius,
            ["center_dist"] = CenterDist,
            ["eccentricity_pct"] = EccentricityPct,
            ["circularity_outer"] = CircularityOuter,
            ["circularity_inner"] = CircularityInner,
        };
        if (MinWall is double w) d["min_wall"] = w;
        return d;
    }
}
