namespace RoboViz;

/// <summary>
/// Optional image/acquisition settings written to one camera when it is armed.
/// Stored per slot in camera_slots.json under "CameraSettings".
///
/// Every field is optional: a field left out (null) is NOT written, so the camera keeps
/// whatever value is saved on it (e.g. set through the MVS client). A slot with no
/// "CameraSettings" block at all is not touched.
///
/// Fields are applied in dependency order (auto-mode off before the value, enable before
/// the value). A field whose camera feature is currently read-only is skipped and logged
/// rather than failing the camera; every write is read back and logged to gpu_init.log.
/// </summary>
public class CameraSettings
{
    /// <summary>"Off" | "Once" | "Continuous". Must be "Off" for <see cref="ExposureTime"/> to be writable.</summary>
    public string? ExposureAuto { get; set; }

    /// <summary>Exposure time in microseconds.</summary>
    public double? ExposureTime { get; set; }

    /// <summary>"Off" | "Once" | "Continuous". Must be "Off" for <see cref="Gain"/> to be writable.</summary>
    public string? GainAuto { get; set; }

    /// <summary>Analog gain in dB.</summary>
    public double? Gain { get; set; }

    /// <summary>Black level (integer, camera units).</summary>
    public long? BlackLevel { get; set; }

    /// <summary>Enables gamma correction.</summary>
    public bool? GammaEnable { get; set; }

    /// <summary>"sRGB" | "User". With "sRGB" the camera uses a fixed curve and <see cref="Gamma"/> is read-only.</summary>
    public string? GammaSelector { get; set; }

    /// <summary>Gamma value; only writable when <see cref="GammaSelector"/> is "User".</summary>
    public double? Gamma { get; set; }

    /// <summary>Digital shift; only writable when the camera's DigitalShiftEnable is on.</summary>
    public double? DigitalShift { get; set; }

    /// <summary>Sharpness; only writable when the camera's SharpnessEnable is on.</summary>
    public long? Sharpness { get; set; }

    /// <summary>Must be true for <see cref="AcquisitionFrameRate"/> to take effect.</summary>
    public bool? AcquisitionFrameRateEnable { get; set; }

    /// <summary>
    /// Max acquisition frame rate (fps). In hardware-trigger mode this caps the trigger rate:
    /// triggers arriving faster than 1 / rate are ignored by the camera.
    /// </summary>
    public double? AcquisitionFrameRate { get; set; }
}
