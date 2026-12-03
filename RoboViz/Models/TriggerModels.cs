using System;
using System.IO;
using System.Text.Json;

namespace RoboViz;

/// <summary>
/// Logical output channels that can be driven either by Modbus coils or by HTTP endpoints.
/// </summary>
public enum OutputChannel
{
    ReadyT1,
    ReadyT2,
    Cam1Rework,
    Cam1Reject,
    Cam234Reject,
    Cam2Rework,
}

/// <summary>
/// Configuration loaded from trigger_config.json.
/// </summary>
public class TriggerConfig
{
    public string ComPort { get; set; } = "COM7";
    public int BaudRate { get; set; } = 115200;
    public byte SlaveId { get; set; } = 1;
    public ushort TriggerCoil_Cam13 { get; set; } = 0;
    public ushort TriggerCoil_Cam24 { get; set; } = 1;
    public ushort OutputCoilAddress { get; set; } = 10;
    public int CaptureDelayMs { get; set; } = 50;
    public int PollIntervalMs { get; set; } = 200;

    /// <summary>
    /// Hardware-trigger pipeline: frames from the cameras of one trigger group that arrive within this many
    /// milliseconds of the group's first frame belong to the same part. Must exceed the arrival spread of one
    /// part (factory log: up to ~115 ms between CAM4 and CAM2) and be shorter than the gap between parts
    /// (factory log: at least ~890 ms). A camera that delivers nothing within the window is treated as missing.
    /// </summary>
    public int SetWindowMs { get; set; } = 500;

    /// <summary>
    /// Output communication backend. Supported values: "modbus" and "http".
    /// </summary>
    public string CommunicationMode { get; set; } = "modbus";

    /// <summary>
    /// Geometric measurement method for CAM 1 (slot 0).
    /// "opencv" = absdiff mask + contour hierarchy (default).
    /// "yolo"   = same YOLO11n-seg contour model used by CAM 2.
    /// </summary>
    public string Cam1GeoMethod { get; set; } = "opencv";

    /// <summary>
    /// Mask R-CNN: a detection (score >= 0.5) counts as a defect only when its mask has at least this many
    /// pixels (mask value > 0.5) on the 512x384 model input. Smaller patches are ignored and drawn dimmed in
    /// the overlay. 0 = off (every detection counts). Starting value; can be changed in the UI while running.
    /// One model-input pixel is ~5.3 x 5.3 raw pixels on CAM1/CAM2 (letterboxed) and 4 x 4 on CAM3/CAM4.
    /// </summary>
    public int MinDefectAreaPx { get; set; } = 0;

    /// <summary>
    /// HTTP endpoints for each logical output channel.
    /// The app POSTs plain-text "1" to activate and "0" to deactivate.
    /// </summary>
    public HttpOutputConfig HttpOutputs { get; set; } = new();

    /// <summary>
    /// Legacy mode selector kept for configuration compatibility.
    /// "software": Modbus polling detects trigger, then captures frames.
    /// "hardware": sensor wired directly to camera trigger input, frames arrive automatically.
    /// </summary>
    public string CameraTriggerMode { get; set; } = "software";

    /// <summary>
    /// Rejection output coil configuration (addresses, delays, conflict priority).
    /// </summary>
    public OutputCoilConfig OutputCoils { get; set; } = new();

    /// <summary>
    /// Per-camera slot configuration. Default: 3 cameras on Trigger 1, 1 on Trigger 2.
    /// </summary>
    /// <summary>
    /// Per-camera slot configuration. Default mapping:
    ///   CAM 1 (slot 0)              ? Trigger 1, full geo (cam1 OpenCV pipeline) + MaskRCNN
    ///   CAM 2 (slot 1)              ? Trigger 2, YOLO-bbox geo + MaskRCNN
    ///   CAM 3, CAM 4 (slots 2, 3)   ? Trigger 2, NO geo (resize only) + MaskRCNN
    /// </summary>
    public CameraSlotConfig[] CameraSlots { get; set; } =
    [
        new() { Slot = 0, TriggerGroup = 1, Detector = "MaskRCNN", CaptureDelayMs = 50, SkipGeoMeasurement = false },
        new() { Slot = 1, TriggerGroup = 2, Detector = "MaskRCNN", CaptureDelayMs = 50, SkipGeoMeasurement = false },
        new() { Slot = 2, TriggerGroup = 2, Detector = "MaskRCNN", CaptureDelayMs = 50, SkipGeoMeasurement = true  },
        new() { Slot = 3, TriggerGroup = 2, Detector = "MaskRCNN", CaptureDelayMs = 50, SkipGeoMeasurement = true  },
    ];

    /// <summary>Coil address for trigger group 1.</summary>
    public ushort GetTriggerCoil(TriggerType type) =>
        type == TriggerType.Trigger1 ? TriggerCoil_Cam13 : TriggerCoil_Cam24;

    /// <summary>trigger_config.json in the settings folder: &lt;solution folder&gt;\RoboViz\Assets when running from the
    /// source tree, shared by Debug, Release and RoboViz.Bench (see <see cref="ConfigPaths"/>).</summary>
    public static string DefaultPath => ConfigPaths.Get("trigger_config.json");

    public static TriggerConfig Load(string? path = null)
    {
        path ??= DefaultPath;
        MaskRCNNDetector.LogDiag($"[TriggerConfig] Loading from: {path}");

        if (!File.Exists(path))
        {
            MaskRCNNDetector.LogDiag($"[TriggerConfig] File NOT FOUND at: {path} — using class defaults.");
            var cfg = new TriggerConfig();
            MaskRCNNDetector.LogDiag($"[TriggerConfig] Defaults: {cfg.ComPort} @ {cfg.BaudRate}, slave {cfg.SlaveId}");
            return cfg;
        }

        var json = File.ReadAllText(path);
        var config = JsonSerializer.Deserialize<TriggerConfig>(json) ?? new TriggerConfig();
        MaskRCNNDetector.LogDiag($"[TriggerConfig] Loaded: {config.ComPort} @ {config.BaudRate}, slave {config.SlaveId}, " +
            $"trigger coils {config.TriggerCoil_Cam13}/{config.TriggerCoil_Cam24}, output coil {config.OutputCoilAddress}, " +
            $"poll {config.PollIntervalMs}ms, mode {config.CommunicationMode}");
        return config;
    }

    public void Save(string? path = null)
    {
        path ??= DefaultPath;
        var json = JsonSerializer.Serialize(this, new JsonSerializerOptions { WriteIndented = true });
        File.WriteAllText(path, json);
    }
}

/// <summary>
/// HTTP output endpoint configuration.
/// </summary>
public class HttpOutputConfig
{
    public string ReadyCoil_T1 { get; set; } = string.Empty;
    public string ReadyCoil_T2 { get; set; } = string.Empty;
    public string Cam1_ReworkCoil { get; set; } = string.Empty;
    public string Cam1_RejectCoil { get; set; } = string.Empty;
    public string Cam234_RejectCoil { get; set; } = string.Empty;
    public string Cam2_ReworkCoil { get; set; } = string.Empty;

    public string? GetUrl(OutputChannel channel) => channel switch
    {
        OutputChannel.ReadyT1 => ReadyCoil_T1,
        OutputChannel.ReadyT2 => ReadyCoil_T2,
        OutputChannel.Cam1Rework => Cam1_ReworkCoil,
        OutputChannel.Cam1Reject => Cam1_RejectCoil,
        OutputChannel.Cam234Reject => Cam234_RejectCoil,
        OutputChannel.Cam2Rework => Cam2_ReworkCoil,
        _ => null,
    };
}

/// <summary>
/// Output coil addresses, delays, and conflict priority for conveyor rejection.
/// </summary>
public class OutputCoilConfig
{
    /// <summary>Coil address: CAM 1 rework (sensor 3001).</summary>
    public ushort Cam1_ReworkCoil { get; set; } = 3010;
    /// <summary>Coil address: CAM 1 reject (sensor 3001).</summary>
    public ushort Cam1_RejectCoil { get; set; } = 3011;
    /// <summary>Coil address: CAM 2/3/4 reject (sensor 3002).</summary>
    public ushort Cam234_RejectCoil { get; set; } = 3012;
    /// <summary>Coil address: CAM 2 rework (sensor 3002).</summary>
    public ushort Cam2_ReworkCoil { get; set; } = 3013;

    /// <summary>Delay (ms) before activating CAM 1 rework coil after verdict.</summary>
    public int Cam1_ReworkDelayMs { get; set; } = 500;
    /// <summary>Delay (ms) before activating CAM 1 reject coil after verdict.</summary>
    public int Cam1_RejectDelayMs { get; set; } = 500;
    /// <summary>Delay (ms) before activating CAM 2/3/4 reject coil after verdict.</summary>
    public int Cam234_RejectDelayMs { get; set; } = 500;
    /// <summary>Delay (ms) before activating CAM 2 rework coil after verdict.</summary>
    public int Cam2_ReworkDelayMs { get; set; } = 500;

    /// <summary>How long (ms) the coil stays ON before being turned OFF.</summary>
    public int CoilOnDurationMs { get; set; } = 200;

    /// <summary>
    /// Conflict resolution when CAM 2 gives REWORK but CAM 3/4 gives REJECT.
    /// "rework" (default): the part is REWORK - only the rework coil fires (Mask R-CNN on CAM 3/4 never says
    /// REWORK, so CAM 2's geometry verdict must decide). "reject": only the reject coil fires.
    /// </summary>
    public string ConflictPriority { get; set; } = "rework";

    // ?? Per-trigger READY handshake coils ??????????????????????????????????
    // Latched (not pulsed): set to 0 at the start of ProcessTrigger for that
    // group, set back to 1 once the batch is done. The PLC ANDs both coils
    // to drive the operator buzzer / "place next part" lamp.
    // Set the coil address to 0 to disable that group's handshake.

    /// <summary>Coil address: TriggerGroup 1 ready-for-next-trigger handshake.</summary>
    public ushort ReadyCoil_T1 { get; set; } = 4001;
    /// <summary>Coil address: TriggerGroup 2 ready-for-next-trigger handshake.</summary>
    public ushort ReadyCoil_T2 { get; set; } = 4002;

    /// <summary>Convenience accessor: ready coil for a given trigger group.</summary>
    public ushort GetReadyCoil(int triggerGroup) =>
        triggerGroup == 1 ? ReadyCoil_T1 : ReadyCoil_T2;
}

/// <summary>
/// Which trigger group fired.
/// </summary>
public enum TriggerType { Trigger1, Trigger2 }

/// <summary>
/// Raised by <see cref="TriggerService"/> the moment the output decision for a part is known
/// (possibly before every camera has finished).
/// </summary>
/// <param name="TriggerGroup">Trigger group of the part.</param>
/// <param name="Coil">Coil to fire (e.g. "Cam234_Reject"), or null when no coil is needed.</param>
/// <param name="DecidedAt">PC clock when the decision was made.</param>
/// <param name="ReferenceTime">Moment the coil delay is measured from (sentinel camera capture time).</param>
/// <param name="FirstFrameArrival">PC clock when the first frame of the part arrived.</param>
public readonly record struct CoilDecision(
    int TriggerGroup, string? Coil, DateTime DecidedAt, DateTime ReferenceTime, DateTime FirstFrameArrival);

/// <summary>
/// Status of a single poll cycle from the producer thread.
/// Reported to the UI for live read feedback.
/// </summary>
/// <param name="Success">True if both coils were read successfully.</param>
/// <param name="Coil1Value">Current value of trigger coil 1 (only valid when Success=true).</param>
/// <param name="Coil2Value">Current value of trigger coil 2 (only valid when Success=true).</param>
/// <param name="ConsecutiveFailures">Number of consecutive read failures (0 when Success=true).</param>
/// <param name="ErrorMessage">Error message on failure, null on success.</param>
public readonly record struct TriggerPollStatus(
    bool Success,
    bool Coil1Value,
    bool Coil2Value,
    int ConsecutiveFailures,
    string? ErrorMessage);

/// <summary>
/// Result posted from the consumer back to the UI.
/// </summary>
public class TriggerResultEvent
{
    public required TriggerType Type { get; init; }
    public required InspectionResult[] Results { get; init; }
    /// <summary>Camera slot indices corresponding to each result.</summary>
    public required int[] Slots { get; init; }
    public required long BatchMs { get; init; }
    /// <summary>Earliest camera capture of the part (part under the camera) -> last verdict known, in ms.
    /// Null if the camera clocks are not synced.</summary>
    public double? CaptureToVerdictMs { get; init; }
    /// <summary>First frame of the part received by the PC -> last verdict known, in ms.</summary>
    public double? FirstArrivalToVerdictMs { get; init; }
    public bool ModbusWriteOk { get; init; }
    public string? ModbusError { get; init; }
    /// <summary>Which output coils were activated (e.g. "Cam1_Rework@3010").</summary>
    public string? CoilsActivated { get; init; }
}
