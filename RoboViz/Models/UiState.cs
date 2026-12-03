using System;
using System.IO;
using System.Text.Json;

namespace RoboViz;

/// <summary>
/// Operator choices that must survive a restart, stored in ui_state.json in the settings folder next to
/// camera_slots.json (&lt;solution folder&gt;\RoboViz\Assets when running from the source tree, see <see cref="ConfigPaths"/>).
/// Written by the app only (not a hand-edited config, not copied by the build), so a rebuild never resets it.
/// </summary>
public class UiState
{
    /// <summary>Part model selected with the MODEL buttons ("Model 1" / "Model 2"). Before 2026-12-03 RoboViz always
    /// started on Model 2, so after a restart Model 1 parts were judged with Model 2 limits until someone clicked
    /// Model 1.</summary>
    public string SelectedModel { get; set; } = "Model 2";

    public static string DefaultPath => ConfigPaths.Get("ui_state.json");

    /// <summary>Saved state, or the defaults when the file is missing or unreadable (never throws).</summary>
    public static UiState Load(string? path = null)
    {
        path ??= DefaultPath;
        try
        {
            if (File.Exists(path))
            {
                var s = JsonSerializer.Deserialize<UiState>(File.ReadAllText(path));
                if (s != null)
                {
                    if (s.SelectedModel is not ("Model 1" or "Model 2"))
                        s.SelectedModel = "Model 2";
                    return s;
                }
            }
        }
        catch (Exception ex)
        {
            MaskRCNNDetector.LogDiag($"[UiState] {path} unreadable ({ex.Message}) - using defaults");
        }
        return new UiState();
    }

    /// <summary>Write the state; failures are logged, not thrown (a lost preference must not stop inspection).</summary>
    public void Save(string? path = null)
    {
        path ??= DefaultPath;
        try
        {
            string tmp = path + ".tmp";
            File.WriteAllText(tmp, JsonSerializer.Serialize(this, new JsonSerializerOptions { WriteIndented = true }));
            File.Move(tmp, path, overwrite: true);   // never leaves a half-written file behind
        }
        catch (Exception ex)
        {
            MaskRCNNDetector.LogDiag($"[UiState] save to {path} failed: {ex.Message}");
        }
    }
}
