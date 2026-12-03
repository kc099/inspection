using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using MvCameraControl;

namespace RoboViz;

/// <summary>
/// Manages multiple HikRobot cameras for streaming acquisition.
/// Each camera runs in continuous mode on its own grab thread.
/// The latest frame from each camera is always available via <see cref="GetLatestFrame"/>.
/// </summary>
public class CameraManager : IFrameSource, IDisposable
{
    /// <summary>
    /// Camera indices to open (0-based, in enumeration order).
    /// Change these to match your physical camera wiring.
    /// </summary>
    public static int[] CameraIndices { get; set; } = [0, 1, 2, 3];

    public int CameraCount => CameraIndices.Length;
    public bool IsStreaming { get; private set; }
    public bool IsHardwareTrigger { get; private set; }

    private readonly List<IDeviceInfo> _deviceInfoList = [];
    private readonly IDevice?[] _devices;
    private readonly Bitmap?[] _latestFrames;
    private readonly long[] _frameSequence; // Increments on every new frame
    private readonly DateTime?[] _latestCaptureTimes; // PC-clock moment the camera captured the latest frame
    private readonly DateTime[] _latestArrivalTimes;  // PC-clock moment the latest frame was fully received
    private readonly CameraClockSync?[] _clockSync;
    private readonly object[] _frameLocks;
    private readonly ManualResetEventSlim[] _frameArrived; // Signaled when a new frame arrives
    private readonly Thread?[] _grabThreads;
    private readonly bool[] _grabbing;
    private readonly CameraSettings?[] _armedSettings; // read back from each camera after it was armed
    private bool _sdkInitialized;

    public CameraManager()
    {
        int count = CameraIndices.Length;
        _devices = new IDevice?[count];
        _latestFrames = new Bitmap?[count];
        _frameSequence = new long[count];
        _latestCaptureTimes = new DateTime?[count];
        _latestArrivalTimes = new DateTime[count];
        _clockSync = new CameraClockSync?[count];
        _frameLocks = new object[count];
        _frameArrived = new ManualResetEventSlim[count];
        _grabThreads = new Thread?[count];
        _grabbing = new bool[count];
        _armedSettings = new CameraSettings?[count];
        for (int i = 0; i < count; i++)
        {
            _frameLocks[i] = new object();
            _frameArrived[i] = new ManualResetEventSlim(false);
        }
    }

    /// <summary>
    /// Path to MVS native runtime DLLs.
    /// Change this if your MVS SDK is installed elsewhere.
    /// </summary>
    public static string MvsRuntimePath { get; set; } =
        @"C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64";

    private static void EnsureMvsOnPath()
    {
        if (!Directory.Exists(MvsRuntimePath)) return;
        string path = Environment.GetEnvironmentVariable("PATH", EnvironmentVariableTarget.Process) ?? "";
        if (!path.Contains(MvsRuntimePath, StringComparison.OrdinalIgnoreCase))
        {
            Environment.SetEnvironmentVariable("PATH",
                MvsRuntimePath + ";" + path, EnvironmentVariableTarget.Process);
        }
    }

    public int Initialize()
    {
        if (!_sdkInitialized)
        {
            EnsureMvsOnPath();
            SDKSystem.Initialize();
            _sdkInitialized = true;
        }

        _deviceInfoList.Clear();
        var layerType = DeviceTLayerType.MvGigEDevice | DeviceTLayerType.MvUsbDevice
            | DeviceTLayerType.MvGenTLGigEDevice | DeviceTLayerType.MvGenTLCXPDevice
            | DeviceTLayerType.MvGenTLCameraLinkDevice | DeviceTLayerType.MvGenTLXoFDevice;

        int result = DeviceEnumerator.EnumDevices(layerType, out var deviceList);
        if (result != MvError.MV_OK)
            throw new InvalidOperationException($"EnumDevices failed: 0x{result:X}");

        _deviceInfoList.AddRange(deviceList);
        return _deviceInfoList.Count;
    }

    /// <summary>
    /// Get descriptions of all enumerated cameras.
    /// </summary>
    public List<string> GetCameraDescriptions()
    {
        var descriptions = new List<string>();
        for (int i = 0; i < _deviceInfoList.Count; i++)
        {
            var info = _deviceInfoList[i];
            string name = !string.IsNullOrEmpty(info.UserDefinedName)
                ? info.UserDefinedName
                : $"{info.ManufacturerName} {info.ModelName}";
            descriptions.Add($"[{i}] {info.TLayerType}: {name} ({info.SerialNumber})");
        }
        return descriptions;
    }

    /// <summary>Number of cameras found by the last <see cref="Initialize"/>.</summary>
    public int EnumeratedCount => _deviceInfoList.Count;

    /// <summary>Serial number of the camera at an enumeration index (null if out of range or unknown).</summary>
    public string? GetSerialNumber(int deviceIndex) =>
        deviceIndex >= 0 && deviceIndex < _deviceInfoList.Count && !string.IsNullOrWhiteSpace(_deviceInfoList[deviceIndex].SerialNumber)
            ? _deviceInfoList[deviceIndex].SerialNumber.Trim()
            : null;

    /// <summary>Enumeration index of the camera with this serial number in the current session, or -1.
    /// The enumeration order is not guaranteed to be the same in every run; the serial number is.</summary>
    public int FindDeviceIndex(string? serial)
    {
        if (string.IsNullOrWhiteSpace(serial)) return -1;
        for (int i = 0; i < _deviceInfoList.Count; i++)
            if (string.Equals(_deviceInfoList[i].SerialNumber?.Trim(), serial.Trim(), StringComparison.OrdinalIgnoreCase))
                return i;
        return -1;
    }

    /// <summary>Settings read back from the camera of a slot right after it was armed (after the configured
    /// settings were written): what the camera really runs with. Null when the slot has no armed camera.</summary>
    public CameraSettings? GetArmedSettings(int slot) =>
        slot >= 0 && slot < _armedSettings.Length ? _armedSettings[slot] : null;

    private static readonly string StartupLogPath =
        Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "camera_startup.log");
    private static readonly object StartupLogLock = new();

    /// <summary>
    /// Append to camera_startup.log (kept across restarts, unlike gpu_init.log which is rewritten at every start):
    /// which physical camera went to which slot and what exposure / gain it ended up with. Rolled over to
    /// camera_startup.old.log at 2 MB. Never throws.
    /// </summary>
    public static void LogStartup(string message)
    {
        try
        {
            lock (StartupLogLock)
            {
                var fi = new FileInfo(StartupLogPath);
                if (fi.Exists && fi.Length > 2_000_000)
                    File.Move(StartupLogPath, Path.ChangeExtension(StartupLogPath, ".old.log"), overwrite: true);
                File.AppendAllText(StartupLogPath, $"{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff} {message}\n");
            }
        }
        catch { }
    }

    /// <summary>One-line summary of the exposure-related settings, for logs and the details panel.</summary>
    public static string DescribeSettings(CameraSettings? s)
    {
        if (s == null) return "(not read)";
        var parts = new List<string>();
        if (s.ExposureAuto != null) parts.Add($"ExposureAuto {s.ExposureAuto}");
        if (s.ExposureTime is double et) parts.Add($"Exposure {et:0.##} us");
        if (s.GainAuto != null) parts.Add($"GainAuto {s.GainAuto}");
        if (s.Gain is double g) parts.Add($"Gain {g:0.####} dB");
        if (s.GammaEnable is bool ge) parts.Add($"Gamma {(ge ? "on" : "off")}");
        if (s.BlackLevel is long bl) parts.Add($"BlackLevel {bl}");
        return parts.Count > 0 ? string.Join(", ", parts) : "(no readable settings)";
    }

    /// <summary>
    /// Open all cameras specified in <see cref="CameraIndices"/> and start streaming.
    /// </summary>
    public void StartStreaming(IProgress<string>? progress = null)
    {
        if (IsStreaming) return;

        for (int slot = 0; slot < CameraIndices.Length; slot++)
        {
            int camIdx = CameraIndices[slot];
            if (camIdx < 0 || camIdx >= _deviceInfoList.Count)
            {
                progress?.Report($"CAM {slot + 1}: index {camIdx} not found (only {_deviceInfoList.Count} cameras)");
                continue;
            }

            progress?.Report($"Opening CAM {slot + 1} (index {camIdx})...");
            var device = DeviceFactory.CreateDevice(_deviceInfoList[camIdx]);
            int result = device.Open();
            if (result != MvError.MV_OK)
            {
                progress?.Report($"CAM {slot + 1}: Open failed 0x{result:X}");
                continue;
            }

            // Optimize GigE packet size
            if (device is IGigEDevice gigE)
            {
                if (gigE.GetOptimalPacketSize(out int packetSize) == MvError.MV_OK)
                    device.Parameters.SetIntValue("GevSCPSPacketSize", packetSize);
            }

            // Continuous acquisition, no trigger
            device.Parameters.SetEnumValueByString("AcquisitionMode", "Continuous");
            device.Parameters.SetEnumValueByString("TriggerMode", "Off");

            _devices[slot] = device;

            // Start grab thread
            _grabbing[slot] = true;
            int capturedSlot = slot;
            _grabThreads[slot] = new Thread(() => GrabThreadProc(capturedSlot))
            {
                IsBackground = true,
                Name = $"CamGrab_{slot}"
            };
            _grabThreads[slot]!.Start();

            // Start streaming on camera
            result = device.StreamGrabber.StartGrabbing();
            if (result != MvError.MV_OK)
            {
                _grabbing[slot] = false;
                progress?.Report($"CAM {slot + 1}: StartGrabbing failed 0x{result:X}");
                continue;
            }

            progress?.Report($"CAM {slot + 1}: streaming");
        }

        IsStreaming = true;
    }

    /// <summary>
    /// Open all cameras in hardware trigger mode.
    /// Cameras only capture when the external sensor fires via the trigger input line.
    /// The grab thread blocks on GetImageBuffer until a triggered frame arrives.
    /// </summary>
    public void StartHardwareTrigger(CameraSlotConfig[] slotConfigs, IProgress<string>? progress = null)
    {
        if (IsStreaming) return;

        for (int slot = 0; slot < CameraIndices.Length; slot++)
        {
            int camIdx = CameraIndices[slot];
            if (camIdx < 0 || camIdx >= _deviceInfoList.Count)
            {
                progress?.Report($"CAM {slot + 1}: index {camIdx} not found (only {_deviceInfoList.Count} cameras)");
                continue;
            }

            progress?.Report($"Opening CAM {slot + 1} (index {camIdx}) [HW trigger]...");
            var device = DeviceFactory.CreateDevice(_deviceInfoList[camIdx]);
            int result = device.Open();
            if (result != MvError.MV_OK)
            {
                progress?.Report($"CAM {slot + 1}: Open failed 0x{result:X}");
                LogStartup($"CAM {slot + 1}: device index {camIdx} (serial {GetSerialNumber(camIdx) ?? "?"}) OPEN FAILED 0x{result:X}");
                continue;
            }

            // Optimize GigE packet size
            if (device is IGigEDevice gigE)
            {
                if (gigE.GetOptimalPacketSize(out int packetSize) == MvError.MV_OK)
                    device.Parameters.SetIntValue("GevSCPSPacketSize", packetSize);
            }

            // Hardware trigger mode: opto-in (Line0) rising edge
            string trigSrc = slot < slotConfigs.Length ? slotConfigs[slot].TriggerSource : "Line0";
            double trigDelayUs = slot < slotConfigs.Length ? slotConfigs[slot].TriggerDelayUs : 50.0;

            device.Parameters.SetEnumValueByString("AcquisitionMode", "Continuous");
            device.Parameters.SetEnumValueByString("TriggerMode", "On");
            device.Parameters.SetEnumValueByString("TriggerSource", trigSrc);
            device.Parameters.SetEnumValueByString("TriggerActivation", "RisingEdge");
            device.Parameters.SetFloatValue("TriggerDelay", (float)trigDelayUs);

            Debug.WriteLine($"[CameraManager] CAM {slot + 1}: TriggerMode=On, Source={trigSrc}, Activation=RisingEdge, Delay={trigDelayUs}µs");

            // Optional per-camera image settings from camera_slots.json ("CameraSettings").
            var camSettings = slot < slotConfigs.Length ? slotConfigs[slot].CameraSettings : null;
            if (camSettings != null)
            {
                progress?.Report($"CAM {slot + 1}: applying camera settings...");
                ApplyCameraSettings(device, slot, camSettings);
            }

            // What the camera really runs with now (file settings applied, the camera's own values elsewhere).
            _armedSettings[slot] = ReadCameraSettings(device);
            LogStartup($"CAM {slot + 1}: device index {camIdx}, serial {GetSerialNumber(camIdx) ?? "?"}, " +
                       $"settings {(camSettings != null ? "from camera_slots.json" : "NOT in camera_slots.json (camera's own values)")}" +
                       $" -> running with: {DescribeSettings(_armedSettings[slot])}");

            _devices[slot] = device;
            _clockSync[slot] = CameraClockSync.TryCreate(device, slot);

            // Start grab thread (blocks on GetImageBuffer until hardware trigger fires)
            _grabbing[slot] = true;
            int capturedSlot = slot;
            _grabThreads[slot] = new Thread(() => GrabThreadProc(capturedSlot))
            {
                IsBackground = true,
                Name = $"CamGrab_HW_{slot}"
            };
            _grabThreads[slot]!.Start();

            result = device.StreamGrabber.StartGrabbing();
            if (result != MvError.MV_OK)
            {
                _grabbing[slot] = false;
                progress?.Report($"CAM {slot + 1}: StartGrabbing failed 0x{result:X}");
                continue;
            }

            progress?.Report($"CAM {slot + 1}: armed [HW trigger]");
        }

        IsStreaming = true;
        IsHardwareTrigger = true;
    }

    /// <summary>
    /// Write the configured image/acquisition settings to one camera, in dependency order.
    /// Fields left null are not touched. Read-only features are skipped; every write is
    /// checked and read back, and the outcome is logged to Debug output and gpu_init.log.
    /// </summary>
    private static void ApplyCameraSettings(IDevice device, int slot, CameraSettings s)
    {
        string cam = $"CAM {slot + 1}";
        var p = device.Parameters;

        void Log(string msg)
        {
            string line = $"[CamSettings] {cam}: {msg}";
            Debug.WriteLine(line);
            MaskRCNNDetector.LogDiag(line);
            LogStartup(line);
        }

        // Returns false (and logs) when the feature can't be written right now.
        bool Writable(string name)
        {
            if (p.GetNodeAccessMode(name, out XmlAccessMode mode) != MvError.MV_OK)
            {
                Log($"{name} SKIPPED - feature not found on this camera");
                return false;
            }
            if (mode is XmlAccessMode.RW or XmlAccessMode.WO) return true;
            Log($"{name} SKIPPED - feature is {mode} (read-only/unavailable in the camera's current mode)");
            return false;
        }

        void SetEnum(string name, string? value)
        {
            if (value == null || !Writable(name)) return;
            int r = p.SetEnumValueByString(name, value);
            string back = p.GetEnumValue(name, out IEnumValue ev) == MvError.MV_OK ? ev.CurEnumEntry.Symbolic : "?";
            Log(r == MvError.MV_OK
                ? $"{name} = {value} OK (readback {back})"
                : $"{name} = {value} FAILED 0x{r:X} (current {back})");
        }

        void SetBool(string name, bool? value)
        {
            if (value == null || !Writable(name)) return;
            int r = p.SetBoolValue(name, value.Value);
            string back = p.GetBoolValue(name, out bool bv) == MvError.MV_OK ? bv.ToString() : "?";
            Log(r == MvError.MV_OK
                ? $"{name} = {value} OK (readback {back})"
                : $"{name} = {value} FAILED 0x{r:X} (current {back})");
        }

        void SetFloat(string name, double? value)
        {
            if (value == null || !Writable(name)) return;
            int r = p.SetFloatValue(name, (float)value.Value);
            bool got = p.GetFloatValue(name, out IFloatValue fv) == MvError.MV_OK;
            string back = got ? fv.CurValue.ToString("0.####") : "?";
            string range = got ? $", range {fv.Min:0.####}..{fv.Max:0.####}" : "";
            Log(r == MvError.MV_OK
                ? $"{name} = {value} OK (readback {back})"
                : $"{name} = {value} FAILED 0x{r:X} (current {back}{range})");
        }

        void SetInt(string name, long? value)
        {
            if (value == null || !Writable(name)) return;
            int r = p.SetIntValue(name, value.Value);
            bool got = p.GetIntValue(name, out IIntValue iv) == MvError.MV_OK;
            string back = got ? iv.CurValue.ToString() : "?";
            string range = got ? $", range {iv.Min}..{iv.Max} step {iv.Inc}" : "";
            Log(r == MvError.MV_OK
                ? $"{name} = {value} OK (readback {back})"
                : $"{name} = {value} FAILED 0x{r:X} (current {back}{range})");
        }

        // Auto modes off first, otherwise the manual values are read-only.
        SetEnum("ExposureAuto", s.ExposureAuto);
        SetFloat("ExposureTime", s.ExposureTime);
        SetEnum("GainAuto", s.GainAuto);
        SetFloat("Gain", s.Gain);
        SetInt("BlackLevel", s.BlackLevel);

        // Gamma: enable -> selector -> value (value only writable with selector "User").
        SetBool("GammaEnable", s.GammaEnable);
        SetEnum("GammaSelector", s.GammaSelector);
        SetFloat("Gamma", s.Gamma);

        SetFloat("DigitalShift", s.DigitalShift);
        SetInt("Sharpness", s.Sharpness);

        // Frame-rate limit: enable before value.
        SetBool("AcquisitionFrameRateEnable", s.AcquisitionFrameRateEnable);
        SetFloat("AcquisitionFrameRate", s.AcquisitionFrameRate);
    }

    /// <summary>
    /// Current values of the <see cref="CameraSettings"/> features of an open camera. A feature is included only when
    /// it is writable in the camera's present mode (e.g. ExposureTime not while ExposureAuto is on, Gamma only with
    /// GammaSelector "User"), so writing the result back at the next start reproduces the camera's state without
    /// "read-only" skips.
    /// </summary>
    private static CameraSettings ReadCameraSettings(IDevice device)
    {
        var p = device.Parameters;
        bool Rw(string n) => p.GetNodeAccessMode(n, out XmlAccessMode m) == MvError.MV_OK && m == XmlAccessMode.RW;
        string? E(string n) => Rw(n) && p.GetEnumValue(n, out IEnumValue v) == MvError.MV_OK ? v.CurEnumEntry.Symbolic : null;
        double? F(string n) => Rw(n) && p.GetFloatValue(n, out IFloatValue v) == MvError.MV_OK ? Math.Round((double)v.CurValue, 4) : null;
        long? I(string n) => Rw(n) && p.GetIntValue(n, out IIntValue v) == MvError.MV_OK ? v.CurValue : null;
        bool? B(string n) => Rw(n) && p.GetBoolValue(n, out bool v) == MvError.MV_OK ? v : null;
        try
        {
            return new CameraSettings
            {
                ExposureAuto = E("ExposureAuto"),
                ExposureTime = F("ExposureTime"),
                GainAuto = E("GainAuto"),
                Gain = F("Gain"),
                BlackLevel = I("BlackLevel"),
                GammaEnable = B("GammaEnable"),
                GammaSelector = E("GammaSelector"),
                Gamma = F("Gamma"),
                DigitalShift = F("DigitalShift"),
                Sharpness = I("Sharpness"),
                AcquisitionFrameRateEnable = B("AcquisitionFrameRateEnable"),
                AcquisitionFrameRate = F("AcquisitionFrameRate"),
            };
        }
        catch (Exception ex)
        {
            LogStartup($"Reading camera settings failed: {ex.Message}");
            return new CameraSettings();
        }
    }

    /// <summary>
    /// Block until a NEW frame arrives on the given slot (sequence number increments).
    /// Returns the new frame, or null on timeout.
    /// </summary>
    public Bitmap? WaitForNewFrame(int slot, int timeoutMs = 5000)
        => WaitForNewFrame(slot, timeoutMs, out _);

    /// <summary>
    /// As <see cref="WaitForNewFrame(int, int)"/>, also returning the PC-clock moment the camera
    /// captured the frame (null if the camera clock is not synced).
    /// </summary>
    public Bitmap? WaitForNewFrame(int slot, int timeoutMs, out DateTime? captureTime)
    {
        captureTime = null;
        if (slot < 0 || slot >= _latestFrames.Length) return null;

        // Reset the signal so we wait for the NEXT frame
        _frameArrived[slot].Reset();

        // timeoutMs == -1 (Timeout.Infinite) blocks until a frame arrives
        bool arrived = timeoutMs == Timeout.Infinite
            ? _frameArrived[slot].Wait(Timeout.Infinite)
            : _frameArrived[slot].Wait(timeoutMs);

        if (!arrived)
        {
            Debug.WriteLine($"[CameraManager] WaitForNewFrame slot {slot}: timeout ({timeoutMs}ms)");
            return null;
        }

        lock (_frameLocks[slot])
        {
            captureTime = _latestCaptureTimes[slot];
            return _latestFrames[slot] != null ? ImagePrep.DeepCopy(_latestFrames[slot]!) : null;
        }
    }

    /// <inheritdoc/>
    public CameraFrame? WaitForFrameAfter(int slot, long afterSequence, int timeoutMs)
    {
        if (slot < 0 || slot >= _latestFrames.Length) return null;

        var deadline = Environment.TickCount64 + timeoutMs;
        lock (_frameLocks[slot])
        {
            while (_frameSequence[slot] <= afterSequence || _latestFrames[slot] == null)
            {
                long remaining = deadline - Environment.TickCount64;
                if (remaining <= 0) return null;
                Monitor.Wait(_frameLocks[slot], (int)remaining); // pulsed by the grab thread on every frame
            }

            // Native-format deep copy: ~1 ms, vs ~13-23 ms for the 32bpp conversion done by new Bitmap(src).
            return new CameraFrame(ImagePrep.DeepCopy(_latestFrames[slot]!), _frameSequence[slot],
                _latestArrivalTimes[slot], _latestCaptureTimes[slot]);
        }
    }

    /// <summary>
    /// Get the current frame sequence number for a slot (for detecting new frames).
    /// </summary>
    public long GetFrameSequence(int slot)
    {
        if (slot < 0 || slot >= _frameSequence.Length) return 0;
        lock (_frameLocks[slot]) { return _frameSequence[slot]; }
    }

    /// <summary>
    /// Stop streaming on all cameras and close devices.
    /// </summary>
    public void StopStreaming()
    {
        if (!IsStreaming) return;

        // Signal all threads to stop
        for (int i = 0; i < _grabbing.Length; i++)
            _grabbing[i] = false;

        // Wait for threads to finish
        for (int i = 0; i < _grabThreads.Length; i++)
        {
            _grabThreads[i]?.Join(2000);
            _grabThreads[i] = null;
        }

        // Stop grabbing and close devices
        for (int i = 0; i < _devices.Length; i++)
        {
            if (_devices[i] != null)
            {
                try { _devices[i]!.StreamGrabber.StopGrabbing(); } catch { }
                try { _devices[i]!.Close(); } catch { }
                try { _devices[i]!.Dispose(); } catch { }
                _devices[i] = null;
            }
            _clockSync[i] = null;
            _armedSettings[i] = null;
        }

        IsStreaming = false;
        IsHardwareTrigger = false;
    }

    /// <summary>
    /// Get the latest captured frame from a camera slot.
    /// Returns null if no frame is available yet.
    /// </summary>
    public Bitmap? GetLatestFrame(int slot)
    {
        if (slot < 0 || slot >= _latestFrames.Length) return null;
        lock (_frameLocks[slot])
        {
            return _latestFrames[slot] != null ? ImagePrep.DeepCopy(_latestFrames[slot]!) : null;
        }
    }

    /// <summary>
    /// Get the latest frame with its sequence number. Returns (null, 0) if no frame available.
    /// Allows caller to detect if frame changed since last call.
    /// </summary>
    public (Bitmap? frame, long sequence) GetLatestFrameWithSequence(int slot)
    {
        if (slot < 0 || slot >= _latestFrames.Length) return (null, 0);
        lock (_frameLocks[slot])
        {
            return (_latestFrames[slot] != null ? ImagePrep.DeepCopy(_latestFrames[slot]!) : null, _frameSequence[slot]);
        }
    }

    /// <summary>
    /// Get latest frames from all camera slots. Null entries for cameras not yet ready.
    /// </summary>
    public Bitmap?[] GetAllLatestFrames()
    {
        var frames = new Bitmap?[CameraIndices.Length];
        for (int i = 0; i < frames.Length; i++)
            frames[i] = GetLatestFrame(i);
        return frames;
    }

    private void GrabThreadProc(int slot)
    {
        var device = _devices[slot];
        if (device == null) return;

        // Hardware trigger: use longer timeout since frames only arrive on sensor fire
        uint grabTimeout = IsHardwareTrigger ? 5000u : 1000u;

        while (_grabbing[slot])
        {
            int result = device.StreamGrabber.GetImageBuffer(grabTimeout, out IFrameOut? frameOut);
            if (result == MvError.MV_OK && frameOut != null)
            {
                try
                {
                    var bmp = frameOut.Image.ToBitmap();
                    if (bmp != null)
                    {
                        var captureTime = _clockSync[slot]?.ToHostTime((long)frameOut.DevTimeStamp);
                        if (captureTime is DateTime ct)
                        {
                            // Sanity check: capture must precede arrival by a plausible transfer time
                            double latencyMs = (DateTime.Now - ct).TotalMilliseconds;
                            Debug.WriteLine($"[CameraManager] CAM {slot + 1}: capture->arrival {latencyMs:F1}ms");
                            if (latencyMs < 0 || latencyMs > 1000)
                            {
                                Debug.WriteLine($"[CameraManager] CAM {slot + 1}: implausible capture time, discarding and resyncing");
                                captureTime = null;
                                _clockSync[slot]!.Resync(device);
                            }
                        }

                        lock (_frameLocks[slot])
                        {
                            _latestFrames[slot]?.Dispose();
                            _latestFrames[slot] = bmp;
                            _latestCaptureTimes[slot] = captureTime;
                            _latestArrivalTimes[slot] = DateTime.Now;
                            _frameSequence[slot]++;
                            Monitor.PulseAll(_frameLocks[slot]); // wake WaitForFrameAfter callers
                        }
                        // Signal any thread waiting for a new frame on this slot
                        _frameArrived[slot].Set();

                        // Keep the camera/PC clock pairing fresh (drift); done after signalling so it never delays a frame
                        _clockSync[slot]?.ResyncIfStale(device);
                    }
                }
                finally
                {
                    device.StreamGrabber.FreeImageBuffer(frameOut);
                }
            }
        }
    }

    public void Dispose()
    {
        StopStreaming();

        for (int i = 0; i < _latestFrames.Length; i++)
        {
            lock (_frameLocks[i])
            {
                _latestFrames[i]?.Dispose();
                _latestFrames[i] = null;
            }
            _frameArrived[i].Dispose();
        }

        if (_sdkInitialized)
        {
            try { SDKSystem.Finalize(); } catch { }
        }
    }
}
