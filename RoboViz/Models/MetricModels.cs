namespace RoboViz;

/// <summary>
/// Geometric metrics used for rework/reject evaluation (the 6 of inspection_gui.py plus min_wall).
/// OverridesRework: a fail of this metric makes the part REJECT even when rework metrics also fail
/// (missing material cannot be reworked).
/// </summary>
public record MetricDef(
    string Key,
    string DisplayName,
    string Unit,
    string ThreshType,   // "range", "min", "max"
    int Decimals,
    string VerdictCategory, // "rework" or "reject"
    bool OverridesRework = false
);

public record MetricThreshold(double Lo, double Hi);

public record MetricEvalResult(
    string Key,
    string DisplayName,
    string Unit,
    double Value,
    double Lo,
    double Hi,
    bool Passed,
    string VerdictCategory,
    int Decimals
);
