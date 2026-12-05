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

    // ── Camera health / reconnect (2026-12-05) ──
    // A camera that stops delivering (dropped off the network, SDK error, an exception while handling a frame) used to
    // stay silent until the program was restarted: errors from GetImageBuffer were ignored and an exception ended the
    // camera's grab thread. Now every such event is written to runtime.log and the camera is re-opened (same trigger
    // setup and camera settings) on: an SDK disconnect event, IsConnected = false, repeated GetImageBuffer errors, or a
    // request from the pipeline (parts without this camera's frame while the other cameras of its group delivered).
    private const uint GrabTimeoutMs = 1000;           // short, so a reconnect request is acted on within ~1 s
    private const int ErrorsBeforeReconnect = 20;      // GetImageBuffer errors in a row (timeouts do not count)
    private const long ConnectedCheckIntervalMs = 5000;
    private static readonly DeviceTLayerType EnumLayers = DeviceTLayerType.MvGigEDevice | DeviceTLayerType.MvUsbDevice
        | DeviceTLayerType.MvGenTLGigEDevice | DeviceTLayerType.MvGenTLCXPDevice
        | DeviceTLayerType.MvGenTLCameraLinkDevice | DeviceTLayerType.MvGenTLXoFDevice;
    private static readonly object ReconnectLock = new();  // one camera re-opens at a time

    private CameraSlotConfig[] _slotConfigs = [];       // hardware-trigger setup, re-applied on a reconnect
    private volatile bool _hwMode;
    private readonly string?[] _serials;                // serial number of the camera opened in each slot
    private readonly IDeviceInfo?[] _openedInfo;
    private readonly object[] _deviceLocks;             // guards _devices[slot] / _clockSync[slot] swaps
    private readonly SlotHealth[] _health;

    /// <summary>Per-slot camera state; fields guarded by lock (this).</summary>
    private sealed class SlotHealth
    {
        public bool Armed;
        public string State = "OK";            // OK | DISCONNECTED | RECONNECTING | RECONNECT FAILED
        public bool ReconnectPending;
        public string? ReconnectReason;
        public int Attempt;                    // re-open attempts since the request
        public DateTime NextAttemptAt;
        public int Reconnects;                 // successful re-opens since the stream started
        public DateTime? LastReconnectAt;
        public string? LastProblem;
        public DateTime? LastProblemAt;
        public int ConsecutiveErrors;
        public long LastConnectedCheck;
        public long LostPacketFrames;
    }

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
        _serials = new string?[count];
        _openedInfo = new IDeviceInfo?[count];
        _deviceLocks = new object[count];
        _health = new SlotHealth[count];
        for (int i = 0; i < count; i++)
        {
            _frameLocks[i] = new object();
            _frameArrived[i] = new ManualResetEventSlim(false);
            _deviceLocks[i] = new object();
            _health[i] = new SlotHealth();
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
        int result = DeviceEnumerator.EnumDevices(EnumLayers, out var deviceList);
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
        _slotConfigs = slotConfigs;
        _hwMode = true;

        for (int slot = 0; slot < CameraIndices.Length; slot++)
        {
            int camIdx = CameraIndices[slot];
            if (camIdx < 0 || camIdx >= _deviceInfoList.Count)
            {
                progress?.Report($"CAM {slot + 1}: index {camIdx} not found (only {_deviceInfoList.Count} cameras)");
                continue;
            }

            progress?.Report($"Opening CAM {slot + 1} (index {camIdx}) [HW trigger]...");
            var info = _deviceInfoList[camIdx];
            string who = $"CAM {slot + 1}: device index {camIdx}, serial {GetSerialNumber(camIdx) ?? "?"}";
            if (!OpenAndArm(slot, info, progress, who, reconnect: false, out string error))
            {
                progress?.Report($"CAM {slot + 1}: {error}");
                LogStartup($"{who} FAILED: {error}");
                continue;
            }
            _serials[slot] = GetSerialNumber(camIdx);
            _openedInfo[slot] = info;
            var h = _health[slot];
            lock (h)
            {
                h.Armed = true; h.State = "OK"; h.ReconnectPending = false; h.Attempt = 0; h.Reconnects = 0;
                h.LastReconnectAt = null; h.LastProblem = null; h.LastProblemAt = null; h.ConsecutiveErrors = 0;
                h.LostPacketFrames = 0; h.LastConnectedCheck = Environment.TickCount64;
            }

            // Grab thread: waits in GetImageBuffer for the hardware-triggered frames; also re-opens the camera if needed.
            _grabbing[slot] = true;
            int capturedSlot = slot;
            _grabThreads[slot] = new Thread(() => GrabThreadProc(capturedSlot))
            {
                IsBackground = true,
                Name = $"CamGrab_HW_{slot}"
            };
            _grabThreads[slot]!.Start();

            progress?.Report($"CAM {slot + 1}: armed [HW trigger]");
        }

        IsStreaming = true;
        IsHardwareTrigger = true;
    }

    /// <summary>
    /// Open one camera, put it in hardware-trigger mode with its slot's trigger source / delay and camera settings, start
    /// streaming and install it in the slot. Used at start and to re-open a camera. Never throws; on failure the camera
    /// is closed again and <paramref name="error"/> says why.
    /// </summary>
    private bool OpenAndArm(int slot, IDeviceInfo info, IProgress<string>? progress, string who, bool reconnect,
        out string error)
    {
        error = "";
        IDevice device;
        try
        {
            device = DeviceFactory.CreateDevice(info);
        }
        catch (Exception ex)
        {
            error = $"CreateDevice failed: {ex.Message}";
            return false;
        }
        try
        {
            int result = device.Open();
            if (result != MvError.MV_OK)
            {
                error = $"Open failed 0x{result:X}";
                try { device.Dispose(); } catch { }
                return false;
            }

            // Optimize GigE packet size
            if (device is IGigEDevice gigE)
            {
                if (gigE.GetOptimalPacketSize(out int packetSize) == MvError.MV_OK)
                    device.Parameters.SetIntValue("GevSCPSPacketSize", packetSize);
            }

            // Hardware trigger mode: opto-in (Line0) rising edge
            var cfg = slot < _slotConfigs.Length ? _slotConfigs[slot] : null;
            string trigSrc = cfg?.TriggerSource ?? "Line0";
            double trigDelayUs = cfg?.TriggerDelayUs ?? 50.0;

            device.Parameters.SetEnumValueByString("AcquisitionMode", "Continuous");
            device.Parameters.SetEnumValueByString("TriggerMode", "On");
            device.Parameters.SetEnumValueByString("TriggerSource", trigSrc);
            device.Parameters.SetEnumValueByString("TriggerActivation", "RisingEdge");
            device.Parameters.SetFloatValue("TriggerDelay", (float)trigDelayUs);

            Debug.WriteLine($"[CameraManager] CAM {slot + 1}: TriggerMode=On, Source={trigSrc}, Activation=RisingEdge, Delay={trigDelayUs}µs");

            // Optional per-camera image settings from camera_slots.json ("CameraSettings").
            var camSettings = cfg?.CameraSettings;
            if (camSettings != null)
            {
                progress?.Report($"CAM {slot + 1}: applying camera settings...");
                ApplyCameraSettings(device, slot, camSettings);
            }

            // What the camera really runs with now (file settings applied, the camera's own values elsewhere).
            _armedSettings[slot] = ReadCameraSettings(device);
            LogStartup($"{who}{(reconnect ? " (re-opened)" : "")}, " +
                       $"settings {(camSettings != null ? "from camera_slots.json" : "NOT in camera_slots.json (camera's own values)")}" +
                       $" -> running with: {DescribeSettings(_armedSettings[slot])}");

            // The SDK reports a lost connection here (on its own thread): re-open the camera.
            device.DeviceExceptionEvent += (_, e) => OnDeviceException(slot, device, e.MsgType.ToString());

            var clock = CameraClockSync.TryCreate(device, slot);
            result = device.StreamGrabber.StartGrabbing();
            if (result != MvError.MV_OK)
            {
                error = $"StartGrabbing failed 0x{result:X}";
                CloseQuietly(device);
                return false;
            }

            lock (_deviceLocks[slot])
            {
                if (reconnect && !Volatile.Read(ref _grabbing[slot]))
                {
                    // StopStreaming ran while this camera was being re-opened: do not leave it open.
                    CloseQuietly(device);
                    error = "stream stopped";
                    return false;
                }
                _devices[slot] = device;
                _clockSync[slot] = clock;
            }
            return true;
        }
        catch (Exception ex)
        {
            error = $"{ex.GetType().Name}: {ex.Message}";
            CloseQuietly(device);
            return false;
        }
    }

    private static void CloseQuietly(IDevice device)
    {
        try { device.StreamGrabber.StopGrabbing(); } catch { }
        try { device.Close(); } catch { }
        try { device.Dispose(); } catch { }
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
            Volatile.Write(ref _grabbing[i], false);

        // Wait for threads to finish (a camera being re-opened can take a few seconds)
        for (int i = 0; i < _grabThreads.Length; i++)
        {
            _grabThreads[i]?.Join(5000);
            _grabThreads[i] = null;
        }

        // Stop grabbing and close devices
        for (int i = 0; i < _devices.Length; i++)
        {
            IDevice? device;
            lock (_deviceLocks[i])
            {
                device = _devices[i];
                _devices[i] = null;
                _clockSync[i] = null;
            }
            if (device != null) CloseQuietly(device);
            _armedSettings[i] = null;
            var h = _health[i];
            lock (h) { h.Armed = false; h.ReconnectPending = false; h.State = "OK"; }
        }

        _hwMode = false;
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

    /// <summary>
    /// One thread per camera: takes the hardware-triggered frames from the SDK and publishes the newest one. It never
    /// ends because of an error (until 2026-12-05 an exception here ended the thread: the crash handler then showed a
    /// message box ON this thread and the camera stayed frozen until a restart, while the other cameras ran on).
    /// It also re-opens its camera when a reconnect is pending.
    /// </summary>
    private void GrabThreadProc(int slot)
    {
        var h = _health[slot];
        while (Volatile.Read(ref _grabbing[slot]))
        {
            bool reconnectNow;
            lock (h) reconnectNow = h.ReconnectPending && DateTime.Now >= h.NextAttemptAt;
            if (reconnectNow)
            {
                Reconnect(slot);
                continue;
            }

            IDevice? device;
            lock (_deviceLocks[slot]) device = _devices[slot];
            if (device == null)
            {
                Thread.Sleep(200); // camera closed after a failed re-open; the next attempt is scheduled
                continue;
            }

            try
            {
                GrabOne(slot, device, h);
            }
            catch (Exception ex)
            {
                NoteProblem(slot, $"frame handling failed: {ex.GetType().Name}: {ex.Message}");
                RuntimeLog.WriteLimited($"grab-ex-{slot}", TimeSpan.FromMinutes(1),
                    () => $"[Camera] CAM {slot + 1}: frame handling failed - frame dropped, camera keeps running: {ex}");
                Thread.Sleep(20);
            }
        }
    }

    private void GrabOne(int slot, IDevice device, SlotHealth h)
    {
        int result = device.StreamGrabber.GetImageBuffer(GrabTimeoutMs, out IFrameOut? frameOut);
        if (result != MvError.MV_OK || frameOut == null)
        {
            if (result == MvError.MV_OK || result == MvError.MV_E_NODATA || result == MvError.MV_E_GC_TIMEOUT)
            {
                // No frame within the timeout: normal between triggers. A camera that dropped off the network can leave
                // GetImageBuffer timing out like this for ever, so check every few seconds that it is still connected.
                CheckStillConnected(slot, device, h);
                return;
            }
            int n;
            lock (h) n = ++h.ConsecutiveErrors;
            NoteProblem(slot, $"GetImageBuffer error 0x{result:X}");
            RuntimeLog.WriteLimited($"grab-err-{slot}", TimeSpan.FromMinutes(1),
                () => $"[Camera] CAM {slot + 1}: GetImageBuffer error 0x{result:X} ({n} in a row)");
            if (n >= ErrorsBeforeReconnect)
                RequestReconnectInternal(slot, $"{n} GetImageBuffer errors in a row (last 0x{result:X})");
            Thread.Sleep(20); // an error can come back at once: do not spin a core
            return;
        }

        lock (h) h.ConsecutiveErrors = 0;
        try
        {
            long lost = Convert.ToInt64(frameOut.LostPacket);
            if (lost > 0)
            {
                long frames;
                lock (h) frames = ++h.LostPacketFrames;
                RuntimeLog.WriteLimited($"lost-{slot}", TimeSpan.FromMinutes(1),
                    () => $"[Camera] CAM {slot + 1}: frame {frameOut.FrameNum} arrived with {lost} lost packet(s) - the image " +
                          $"may be incomplete ({frames} such frame(s) since the stream started)");
            }

            var bmp = frameOut.Image.ToBitmap();
            if (bmp != null)
            {
                var clock = _clockSync[slot];
                var captureTime = clock?.ToHostTime((long)frameOut.DevTimeStamp);
                if (captureTime is DateTime ct)
                {
                    // Sanity check: capture must precede arrival by a plausible transfer time
                    double latencyMs = (DateTime.Now - ct).TotalMilliseconds;
                    Debug.WriteLine($"[CameraManager] CAM {slot + 1}: capture->arrival {latencyMs:F1}ms");
                    if (latencyMs < 0 || latencyMs > 1000)
                    {
                        Debug.WriteLine($"[CameraManager] CAM {slot + 1}: implausible capture time, discarding and resyncing");
                        captureTime = null;
                        clock!.Resync(device);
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

                // A frame arrived: a camera marked disconnected is evidently back.
                lock (h)
                {
                    if (h.State == "DISCONNECTED") h.State = "OK";
                }

                // Keep the camera/PC clock pairing fresh (drift); done after signalling so it never delays a frame
                clock?.ResyncIfStale(device);
            }
        }
        finally
        {
            device.StreamGrabber.FreeImageBuffer(frameOut);
        }
    }

    private void CheckStillConnected(int slot, IDevice device, SlotHealth h)
    {
        long now = Environment.TickCount64;
        lock (h)
        {
            if (now - h.LastConnectedCheck < ConnectedCheckIntervalMs) return;
            h.LastConnectedCheck = now;
        }
        bool connected;
        try { connected = device.IsConnected; }
        catch { return; } // unknown: GetImageBuffer errors / the SDK event / the pipeline still catch a dead camera
        if (connected) return;
        NoteProblem(slot, "camera not connected", "DISCONNECTED");
        RequestReconnectInternal(slot, "the SDK reports the camera as not connected");
    }

    /// <summary>SDK device exception (e.g. DisConnect), raised on an SDK thread.</summary>
    private void OnDeviceException(int slot, IDevice device, string type)
    {
        try
        {
            lock (_deviceLocks[slot])
            {
                if (!ReferenceEquals(_devices[slot], device)) return; // an old device that was already replaced
            }
            NoteProblem(slot, $"camera reported {type}", "DISCONNECTED");
            RuntimeLog.Write($"[Camera] CAM {slot + 1}: SDK device exception {type} (serial {_serials[slot] ?? "?"})");
            RequestReconnectInternal(slot, $"SDK device exception {type}");
        }
        catch { } // never let anything escape into the SDK's thread
    }

    private void NoteProblem(int slot, string text, string? state = null)
    {
        var h = _health[slot];
        lock (h)
        {
            h.LastProblem = text;
            h.LastProblemAt = DateTime.Now;
            if (state != null && h.State != "RECONNECTING") h.State = state;
        }
    }

    /// <inheritdoc/>
    public void RequestReconnect(int slot, string reason, DateTime noFrameSince)
    {
        if (slot < 0 || slot >= _health.Length) return;
        DateTime last;
        long seq;
        lock (_frameLocks[slot])
        {
            last = _latestArrivalTimes[slot];
            seq = _frameSequence[slot];
        }
        if (seq > 0 && last >= noFrameSince)
        {
            // The camera is delivering; its frames just did not reach those parts in time. Re-opening would not help.
            RuntimeLog.WriteLimited($"no-reconnect-{slot}", TimeSpan.FromMinutes(1),
                () => $"[Camera] CAM {slot + 1}: {reason}, but the camera delivered a frame at {last:HH:mm:ss.fff} " +
                      $"(after {noFrameSince:HH:mm:ss.fff}) - not re-opened; its frames are not reaching the parts in time");
            return;
        }
        RequestReconnectInternal(slot, reason);
    }

    private void RequestReconnectInternal(int slot, string reason)
    {
        if (!_hwMode) return; // re-opening re-applies the hardware-trigger setup; continuous streaming is not used on the line
        var h = _health[slot];
        bool first;
        lock (h)
        {
            if (!h.Armed) return;
            first = !h.ReconnectPending;
            if (first)
            {
                h.ReconnectPending = true;
                h.ReconnectReason = reason;
                h.Attempt = 0;
                h.NextAttemptAt = DateTime.Now;
            }
        }
        if (first) RuntimeLog.Write($"[Camera] CAM {slot + 1}: reconnect requested - {reason}");
    }

    /// <summary>Close and re-open the camera of a slot (runs on its grab thread). Retries with back-off on failure.</summary>
    private void Reconnect(int slot)
    {
        var h = _health[slot];
        int attempt;
        string? reason;
        lock (h)
        {
            attempt = ++h.Attempt;
            reason = h.ReconnectReason;
            h.State = "RECONNECTING";
        }
        RuntimeLog.Write($"[Camera] CAM {slot + 1}: re-opening the camera, attempt {attempt} ({reason})");
        var sw = Stopwatch.StartNew();

        IDevice? old;
        lock (_deviceLocks[slot])
        {
            old = _devices[slot];
            _devices[slot] = null;
            _clockSync[slot] = null;
        }
        if (old != null) CloseQuietly(old);

        bool ok = false;
        string error;
        lock (ReconnectLock)
        {
            if (!Volatile.Read(ref _grabbing[slot]))
                error = "stream stopped";
            else if (CurrentDeviceInfo(slot) is IDeviceInfo info)
                ok = OpenAndArm(slot, info, null, $"CAM {slot + 1}: serial {_serials[slot] ?? "?"}", reconnect: true, out error);
            else
                error = "camera not found";
        }

        TimeSpan wait = TimeSpan.FromSeconds(attempt switch { 1 => 2, 2 => 5, 3 => 10, _ => 30 });
        int reconnects;
        lock (h)
        {
            if (ok)
            {
                h.State = "OK";
                h.ReconnectPending = false;
                h.Attempt = 0;
                h.Reconnects++;
                h.LastReconnectAt = DateTime.Now;
                h.ConsecutiveErrors = 0;
                h.LastConnectedCheck = Environment.TickCount64;
            }
            else
            {
                h.State = "RECONNECT FAILED";
                h.LastProblem = $"re-open failed: {error}";
                h.LastProblemAt = DateTime.Now;
                h.NextAttemptAt = DateTime.Now + wait;
            }
            reconnects = h.Reconnects;
        }
        if (ok)
        {
            string msg = $"[Camera] CAM {slot + 1}: re-opened in {sw.ElapsedMilliseconds} ms (re-open #{reconnects} since the stream started)";
            RuntimeLog.Write(msg);
            LogStartup(msg);
        }
        else
        {
            RuntimeLog.Write($"[Camera] CAM {slot + 1}: re-open attempt {attempt} failed after {sw.ElapsedMilliseconds} ms: " +
                             $"{error}; next attempt in {wait.TotalSeconds:F0} s");
        }
    }

    /// <summary>
    /// Device entry for re-opening a slot's camera: a camera that dropped off the network can come back with a new
    /// enumeration entry, so it is looked up again by serial number; the entry used at start is the fallback.
    /// </summary>
    private IDeviceInfo? CurrentDeviceInfo(int slot)
    {
        string? serial = _serials[slot];
        try
        {
            if (serial != null && DeviceEnumerator.EnumDevices(EnumLayers, out var list) == MvError.MV_OK)
            {
                var match = list.FirstOrDefault(d =>
                    string.Equals(d.SerialNumber?.Trim(), serial, StringComparison.OrdinalIgnoreCase));
                if (match != null) return match;
                RuntimeLog.Write($"[Camera] CAM {slot + 1}: serial {serial} not found among {list.Count()} camera(s) - " +
                                 "trying the device entry from the start");
            }
        }
        catch (Exception ex)
        {
            RuntimeLog.Write($"[Camera] CAM {slot + 1}: camera enumeration failed: {ex.Message}");
        }
        return _openedInfo[slot];
    }

    /// <summary>State of a slot's camera for the UI.</summary>
    public CameraSlotStatus GetSlotStatus(int slot)
    {
        if (slot < 0 || slot >= _health.Length)
            return new CameraSlotStatus(false, "OK", null, 0, null, null, null, 0, null, 0);
        DateTime? lastFrame;
        lock (_frameLocks[slot])
            lastFrame = _frameSequence[slot] > 0 ? _latestArrivalTimes[slot] : null;
        var h = _health[slot];
        lock (h)
        {
            return new CameraSlotStatus(h.Armed, h.State, lastFrame, h.Reconnects, h.LastReconnectAt, h.LastProblem,
                h.LastProblemAt, h.Attempt, h.ReconnectPending ? h.NextAttemptAt : null, h.LostPacketFrames);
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

/// <summary>State of one camera slot (<see cref="CameraManager.GetSlotStatus"/>).</summary>
/// <param name="Armed">The slot has a camera that was opened in hardware-trigger mode.</param>
/// <param name="State">OK, DISCONNECTED, RECONNECTING or RECONNECT FAILED.</param>
/// <param name="LastFrameAt">PC time of the camera's latest frame (null: none since the program started).</param>
/// <param name="Reconnects">Successful re-opens since the stream started.</param>
/// <param name="Attempt">Re-open attempts for the pending reconnect (0 = none pending or not tried yet).</param>
/// <param name="NextAttemptAt">When the next re-open is tried (null: no reconnect pending).</param>
/// <param name="LostPacketFrames">Frames that arrived with lost packets since the stream started.</param>
public sealed record CameraSlotStatus(bool Armed, string State, DateTime? LastFrameAt, int Reconnects,
    DateTime? LastReconnectAt, string? LastProblem, DateTime? LastProblemAt, int Attempt, DateTime? NextAttemptAt,
    long LostPacketFrames);
