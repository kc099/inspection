using System;
using System.IO;
using System.Text.Json;

namespace RoboViz;

/// <summary>
/// Per-camera slot configuration.
/// Defines which physical camera, detector, trigger group, and capture delay for each display slot.
/// </summary>
public class CameraSlotConfig
{
    /// <summary>Display slot index (0-3 ? CAM 1-4).</summary>
    public int Slot { get; set; }

    /// <summary>Physical device index from camera enumeration. -1 = not assigned.
    /// Only valid for the current session: the SDK's enumeration order can change between runs, so at start-up
    /// (and before the camera setup dialog) it is re-derived from <see cref="DeviceSerial"/>.</summary>
    public int DeviceIndex { get; set; } = -1;

    /// <summary>Serial number of the physical camera assigned to this slot (saved when the camera setup dialog is
    /// confirmed). This is the slot's stable camera identity across restarts. Null in files saved before
    /// 2026-12-03: such slots fall back to <see cref="DeviceIndex"/> (enumeration position) until the setup is
    /// confirmed once.</summary>
    public string? DeviceSerial { get; set; }

    /// <summary>Detector label for display (always "MaskRCNN").</summary>
    public string Detector { get; set; } = "MaskRCNN";

    /// <summary>
    /// When true, skip geometric measurement and go straight to MaskRCNN inference.
    /// Set for cameras that have no visible hole (e.g. slot 2 and 3 side-view cameras).
    /// </summary>
    public bool SkipGeoMeasurement { get; set; } = false;

    /// <summary>Trigger group (1 or 2). Cameras on the same group fire together.</summary>
    public int TriggerGroup { get; set; } = 1;

    /// <summary>
    /// Delay (ms) after trigger signal before capturing this camera's frame.
    /// Accounts for different exposure times per camera.
    /// </summary>
    public int CaptureDelayMs { get; set; } = 50;

    /// <summary>
    /// Hardware trigger source line on the camera (e.g. "Line0", "Line1").
    /// Used only when CameraTriggerMode is "hardware".
    /// </summary>
    public string TriggerSource { get; set; } = "Line0";

    /// <summary>
    /// Delay in microseconds applied inside the camera after the hardware trigger pulse
    /// before the exposure begins. Default 50 µs.
    /// </summary>
    public double TriggerDelayUs { get; set; } = 0.0;

    /// <summary>
    /// Optional image/acquisition settings (exposure, gain, gamma, frame rate, ...) written
    /// to this camera when it is armed. Null = leave the camera's own saved settings alone.
    /// </summary>
    public CameraSettings? CameraSettings { get; set; }

    /// <summary>camera_slots.json in the settings folder: &lt;solution folder&gt;\RoboViz\Assets when running from the
    /// source tree, shared by Debug and Release (see <see cref="ConfigPaths"/>).</summary>
    public static string DefaultPath => ConfigPaths.Get("camera_slots.json");

    private static readonly JsonSerializerOptions JsonOpts = new()
    {
        WriteIndented = true,
        // Keep camera_slots.json readable: slots without CameraSettings (and unset
        // individual settings) are omitted instead of written as null.
        DefaultIgnoreCondition = System.Text.Json.Serialization.JsonIgnoreCondition.WhenWritingNull,
    };

    /// <summary>Save camera slot configs to JSON.</summary>
    public static void Save(CameraSlotConfig[] configs, string? path = null)
    {
        path ??= DefaultPath;
        string json = JsonSerializer.Serialize(configs, JsonOpts);
        File.WriteAllText(path, json);
    }

    /// <summary>Load camera slot configs from JSON. Returns null if file doesn't exist.</summary>
    public static CameraSlotConfig[]? Load(string? path = null)
    {
        path ??= DefaultPath;
        if (!File.Exists(path)) return null;
        string json = File.ReadAllText(path);
        return JsonSerializer.Deserialize<CameraSlotConfig[]>(json);
    }
}
