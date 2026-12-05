using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Media;
using System.Windows.Threading;
using Microsoft.Win32;

namespace RoboViz
{
    public partial class MainWindow : Window
    {
        private InspectionService? _service;
        private ModbusService? _modbus;
        private TriggerService? _triggerService;
        private OutputCommunicationService? _outputService;
        private TriggerConfig? _triggerConfig;
        private Bitmap? _currentImage;
        private CameraManager? _cameraManager;
        private bool _isStreaming;

        // Background archiver for every triggered frame; toggled by the "Save Frames" checkbox.
        private readonly FrameSaver _frameSaver = new();

        private System.Windows.Controls.Image[] _imageDisplays = null!;
        private TextBlock[] _verdictLabels = null!;
        private TextBlock[] _scoreLabels = null!;
        private TextBlock[] _camLabels = null!;
        private TextBlock[] _camStatus = null!;
        private const int FrameCount = 4;
        private int _activeFrameCount = 4;

        // Per-camera configuration (set via CameraSetupDialog, persisted to camera_slots.json)
        private CameraSlotConfig[] _cameraSlots = LoadOrDefaultSlots();

        // True while the MODEL buttons are set to the saved model at start-up (their Checked handlers must not switch).
        private bool _restoringModelButtons;
        // True while StatusText shows a model-mismatch warning (cleared by a model switch or a part that matches).
        private bool _mismatchShown;


        private static readonly SolidColorBrush PassGreen = new(System.Windows.Media.Color.FromRgb(76, 175, 80));
        private static readonly SolidColorBrush FailRed = new(System.Windows.Media.Color.FromRgb(244, 67, 54));
        private static readonly SolidColorBrush NormalGray = new(System.Windows.Media.Color.FromRgb(200, 200, 200));
        private static readonly SolidColorBrush DimGray = new(System.Windows.Media.Color.FromRgb(110, 110, 118));

        private static readonly SolidColorBrush VerdictPassBg = new(System.Windows.Media.Color.FromRgb(27, 94, 32));
        private static readonly SolidColorBrush VerdictReworkBg = new(System.Windows.Media.Color.FromRgb(230, 126, 34));
        private static readonly SolidColorBrush VerdictRejectBg = new(System.Windows.Media.Color.FromRgb(211, 47, 47));
        private static readonly SolidColorBrush VerdictNeutralBg = new(System.Windows.Media.Color.FromRgb(55, 55, 64));
        private static readonly SolidColorBrush VerdictErrorBg = new(System.Windows.Media.Color.FromRgb(120, 60, 60));
        private static readonly SolidColorBrush ReadyGreen = new(System.Windows.Media.Color.FromRgb(100, 220, 100));
        private static readonly SolidColorBrush WarningAmber = new(System.Windows.Media.Color.FromRgb(255, 183, 77));
        private static readonly SolidColorBrush ErrorRed = new(System.Windows.Media.Color.FromRgb(255, 80, 80));
        private static readonly SolidColorBrush StreamStopRed = new(System.Windows.Media.Color.FromRgb(198, 40, 40));
        private static readonly SolidColorBrush StreamPurple = new(System.Windows.Media.Color.FromRgb(106, 27, 154));

        private static readonly Dictionary<string, SolidColorBrush> VerdictColorMap = new()
        {
            ["PASS"] = PassGreen,
            ["REWORK"] = VerdictReworkBg,
            ["REJECT"] = FailRed,
            ["ERROR"] = VerdictErrorBg,
        };

        static MainWindow()
        {
            PassGreen.Freeze(); FailRed.Freeze(); NormalGray.Freeze(); DimGray.Freeze();
            VerdictPassBg.Freeze(); VerdictReworkBg.Freeze(); VerdictRejectBg.Freeze();
            VerdictNeutralBg.Freeze(); VerdictErrorBg.Freeze();
            ReadyGreen.Freeze(); WarningAmber.Freeze(); ErrorRed.Freeze();
            StreamStopRed.Freeze(); StreamPurple.Freeze();
        }

        private readonly DispatcherTimer _clockTimer;

        public MainWindow()
        {
            InitializeComponent();
            _imageDisplays = [ImageDisplay0, ImageDisplay1, ImageDisplay2, ImageDisplay3];
            _verdictLabels = [VerdictLabel0, VerdictLabel1, VerdictLabel2, VerdictLabel3];
            _scoreLabels = [ScoreLabel0, ScoreLabel1, ScoreLabel2, ScoreLabel3];
            _camLabels = [CamLabel0, CamLabel1, CamLabel2, CamLabel3];
            _camStatus = [CamStatus0, CamStatus1, CamStatus2, CamStatus3];

            _clockTimer = new DispatcherTimer { Interval = TimeSpan.FromSeconds(1) };
            _clockTimer.Tick += (_, _) =>
            {
                DateTimeText.Text = DateTime.Now.ToString("yyyy-MM-dd  HH:mm:ss");
                UpdateCameraHealth();
            };
            _clockTimer.Start();
            DateTimeText.Text = DateTime.Now.ToString("yyyy-MM-dd  HH:mm:ss");

            // Initialize auto-start checkbox from registry state
            ChkAutoStart.IsChecked = App.IsAutoStartEnabled();
        }

        private OutputCommunicationService EnsureOutputService()
        {
            _triggerConfig ??= TriggerConfig.Load();

            if (_outputService != null)
                return _outputService;

            if (string.Equals(_triggerConfig.CommunicationMode, "modbus", StringComparison.OrdinalIgnoreCase))
            {
                _modbus ??= new ModbusService();
                if (!_modbus.IsConnected)
                {
                    _modbus.Connect(_triggerConfig.ComPort, _triggerConfig.BaudRate, _triggerConfig.SlaveId);
                }
            }

            _outputService = new OutputCommunicationService(_triggerConfig, _modbus);
            return _outputService;
        }

        private TriggerConfig EnsureTriggerConfig()
        {
            _triggerConfig ??= TriggerConfig.Load();
            return _triggerConfig;
        }

        private async void Window_Loaded(object sender, RoutedEventArgs e)
        {
            StatusText.Text = "Model: loading...";
            var progress = new Progress<string>(status => 
            {
                StatusText.Text = status;
                // Force UI update during long GPU warmup
                Dispatcher.Invoke(() => { }, System.Windows.Threading.DispatcherPriority.Render);
            });

            try
            {
                // Use longer timeout for PCIe Gen2 systems (up to 3 minutes)
                var loadTask = Task.Run(() =>
                {
                    // Load YOLO contour model FIRST — it's small (CPU, <1s) and is required
                    // by MeasureCam2. Doing it before the long MaskRCNN GPU warmup ensures
                    // it is ready even if the user clicks Analyze the moment _service becomes non-null.
                    string yoloPath = Path.Combine(
                        AppDomain.CurrentDomain.BaseDirectory, "Assets", "yolo11n_seg_contour.onnx");
                    if (File.Exists(yoloPath))
                    {
                        var yolo = new YoloContourDetector();
                        yolo.LoadModel(yoloPath, progress);
                        OringMeasurement.SetCam2YoloDetector(yolo);
                    }
                    else
                    {
                        System.Diagnostics.Debug.WriteLine($"[Init] YOLO contour model not found: {yoloPath}");
                    }

                    // Load cam2 background image (legacy fallback path; cheap)
                    string cam2BgPath = Path.Combine(
                        AppDomain.CurrentDomain.BaseDirectory, "Assets", "background.bmp");
                    if (File.Exists(cam2BgPath))
                        OringMeasurement.LoadCam2Background(cam2BgPath);
                    else
                        System.Diagnostics.Debug.WriteLine($"[Init] Cam2 background not found: {cam2BgPath}");

                    // Now the slow one — MaskRCNN with GPU warmup. _service is assigned
                    // only after this returns, so the Analyze button stays disabled until
                    // both YOLO and MaskRCNN are ready.
                    string modelPath = Path.Combine(
                        AppDomain.CurrentDomain.BaseDirectory, "Assets", "maskrcnn_oring_combined.onnx");

                    if (!File.Exists(modelPath))
                        throw new FileNotFoundException("ONNX model not found at: " + modelPath);

                    var trigCfg = TriggerConfig.Load();
                    // Start on the part model selected last time (ui_state.json in the settings folder; Model 2 when none saved).
                    string startModel = UiState.Load().SelectedModel;
                    MaskRCNNDetector.LogDiag($"[UiState] Starting with {startModel} (saved selection)");
                    _service = new InspectionService(modelPath, scoreThreshold: 0.5f,
                        useGpu: true, progress: progress, modelName: startModel,
                        cam1GeoMethod: trigCfg.Cam1GeoMethod);
                    _service.MinDefectAreaPx = trigCfg.MinDefectAreaPx;
                });

                // Wait with extended timeout for PCIe Gen2 + older CPU
                if (await Task.WhenAny(loadTask, Task.Delay(TimeSpan.FromMinutes(3))) == loadTask)
                {
                    await loadTask; // Propagate any exceptions
                }
                else
                {
                    throw new TimeoutException(
                        "Model loading timed out after 3 minutes. GPU may be too slow or CUDA libraries incompatible. Check gpu_init.log for details.");
                }

                StatusText.Text = $"Model: ready  [{_service!.ActiveProvider}]  ({_service.CurrentModel})";
                StatusText.Foreground = ReadyGreen;
                RestoreModelButtons(_service.CurrentModel);

                VerdictText.Text = "READY";
                VerdictText.Foreground = ReadyGreen;
                VerdictBorder.Background = VerdictNeutralBg;

                if (_service.GpuError != null)
                {
                    StatusText.Foreground = WarningAmber;
                    DetailsText.Text = $"GPU fallback: {_service.GpuError}";
                }

                PopulateMetricsTable();
                UpdateCameraConfigSummary();
                TxtMinDefectArea.Text = _service.MinDefectAreaPx.ToString();

                // Initialize cameras (enumerate devices) but don't arm hardware trigger yet.
                await InitializeCamerasAsync(progress);

                // Auto-start trigger mode and arm cameras for hardware-trigger capture.
                AutoStartTrigger();
            }
            catch (Exception ex)
            {
                StatusText.Text = "Model: failed to load";
                StatusText.Foreground = ErrorRed;
                DetailsText.Text = $"{ex.Message}\n\nCheck gpu_init.log in application directory for detailed diagnostics.";
                
                // Log the full exception
                var logPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "gpu_init.log");
                try
                {
                    File.AppendAllText(logPath, $"\n\n=== MainWindow Exception {DateTime.Now:O} ===\n{ex}\n");
                }
                catch { }
            }
        }

        /// <summary>
        /// Auto-start camera streaming at app launch. Failures are non-fatal (logged to DetailsText).
        /// </summary>
        private async Task AutoStartCamerasAsync(IProgress<string>? progress)
        {
            try
            {
                progress?.Report("Initializing cameras...");
                await StartCameraStreamAsync(progress);
            }
            catch (Exception ex)
            {
                DetailsText.Text += $"\nCamera auto-start failed: {ex.Message}";
                MaskRCNNDetector.LogDiag($"[AutoStart] Camera init failed: {ex.Message}");
            }
        }

        /// <summary>
        /// Apply the persisted slot-to-device mapping to CameraManager before enumeration/arming.
        /// </summary>
        private void ApplyCameraSlotSelection()
        {
            CameraManager.CameraIndices = _cameraSlots
                .Select(c => c.DeviceIndex)
                .ToArray();
        }

        /// <summary>
        /// Initialize camera manager and enumerate devices WITHOUT starting streaming.
        /// Cameras are only armed when trigger mode starts.
        /// </summary>
        private async Task InitializeCamerasAsync(IProgress<string>? progress)
        {
            try
            {
                Debug.WriteLine("[CameraInit] Starting camera enumeration...");
                progress?.Report("Enumerating cameras...");
                ApplyCameraSlotSelection();
                _cameraManager = new CameraManager();
                CameraManager.LogStartup("=== RoboViz start: enumerating cameras ===");

                // After a power-up the cameras can come up later than the PC. Wait (up to CameraWaitSeconds) until every
                // camera saved in camera_slots.json is found, instead of arming a partial camera list.
                var waitSw = Stopwatch.StartNew();
                int found;
                List<string> missing;
                while (true)
                {
                    Debug.WriteLine("[CameraInit] Calling CameraManager.Initialize()...");
                    found = await Task.Run(() => _cameraManager.Initialize());
                    Debug.WriteLine($"[CameraInit] Initialize() returned {found}");
                    missing = MissingSavedCameras();
                    if (missing.Count == 0 || waitSw.Elapsed.TotalSeconds >= CameraWaitSeconds) break;
                    progress?.Report($"Waiting for cameras: {found} found, not yet {string.Join(", ", missing)} " +
                                     $"({waitSw.Elapsed.TotalSeconds:F0} of {CameraWaitSeconds} s)...");
                    await Task.Delay(3000);
                }

                var descriptions = _cameraManager.GetCameraDescriptions();
                CameraManager.LogStartup($"Found {found} camera(s) after {waitSw.Elapsed.TotalSeconds:F0} s: " +
                                         (descriptions.Count > 0 ? string.Join(" | ", descriptions) : "none"));

                // Slot -> this session's device index, from the saved serial numbers (missing cameras -> -1, so
                // TriggerService does not try to arm them).
                string mapping = ResolveSlotDevices();
                ApplyCameraSlotSelection();
                UpdateCameraConfigSummary();

                Debug.WriteLine($"[CameraInit] Found {found} camera(s)");
                if (found == 0)
                {
                    progress?.Report("No cameras found");
                    DetailsText.Text = "No cameras detected. Trigger mode will run without cameras (signal only).";
                    Debug.WriteLine("[CameraInit] No cameras found - no slot armed.");
                    return;
                }

                DetailsText.Text = $"Found {found} camera(s) (ready for triggers):\n" + string.Join("\n", descriptions) +
                                   "\n" + mapping;
                Debug.WriteLine($"[CameraInit] Camera descriptions:\n{string.Join("\n", descriptions)}\n{mapping}");
                progress?.Report(missing.Count == 0
                    ? $"Cameras ready: {found} device(s)"
                    : $"Cameras: {found} found, MISSING {string.Join(", ", missing)}");
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[CameraInit] ERROR: {ex.Message}\n{ex}");
                DetailsText.Text += $"\nCamera enumeration failed: {ex.Message}";
                MaskRCNNDetector.LogDiag($"[CameraInit] Enumeration failed: {ex.Message}");
            }
        }

        /// <summary>How long start-up waits for the cameras saved in camera_slots.json to appear.</summary>
        private const int CameraWaitSeconds = 45;

        /// <summary>Saved cameras not present in the current enumeration (by serial; by position for slots saved
        /// before serials were stored).</summary>
        private List<string> MissingSavedCameras()
        {
            var missing = new List<string>();
            if (_cameraManager == null) return missing;
            foreach (var cfg in _cameraSlots)
            {
                if (!string.IsNullOrWhiteSpace(cfg.DeviceSerial))
                {
                    if (_cameraManager.FindDeviceIndex(cfg.DeviceSerial) < 0)
                        missing.Add($"CAM {cfg.Slot + 1} ({cfg.DeviceSerial})");
                }
                else if (cfg.DeviceIndex >= 0 && cfg.DeviceIndex >= _cameraManager.EnumeratedCount)
                {
                    missing.Add($"CAM {cfg.Slot + 1} (device {cfg.DeviceIndex})");
                }
            }
            return missing;
        }

        /// <summary>
        /// Map every slot to this session's enumeration index from its saved camera serial number. The SDK's camera
        /// order can differ between runs, so a saved index alone could arm the wrong camera in a slot - with that
        /// slot's trigger delay and exposure settings - and leave the right camera on its power-up defaults.
        /// A saved camera that is not found gets -1 (slot not armed). Slots saved before serial numbers were stored
        /// keep their index while that device exists. Returns a readable summary (also in camera_startup.log).
        /// </summary>
        private string ResolveSlotDevices()
        {
            if (_cameraManager == null) return "";
            var lines = new List<string>();
            bool byPositionOnly = false;
            foreach (var cfg in _cameraSlots)
            {
                string cam = $"CAM {cfg.Slot + 1}";
                if (!string.IsNullOrWhiteSpace(cfg.DeviceSerial))
                {
                    cfg.DeviceIndex = _cameraManager.FindDeviceIndex(cfg.DeviceSerial);
                    lines.Add(cfg.DeviceIndex >= 0
                        ? $"{cam}: camera {cfg.DeviceSerial} = device {cfg.DeviceIndex}"
                        : $"{cam}: camera {cfg.DeviceSerial} NOT FOUND - slot not armed");
                }
                else if (cfg.DeviceIndex >= 0)
                {
                    if (cfg.DeviceIndex >= _cameraManager.EnumeratedCount)
                    {
                        lines.Add($"{cam}: device {cfg.DeviceIndex} not present - slot not armed");
                        cfg.DeviceIndex = -1;
                    }
                    else
                    {
                        byPositionOnly = true;
                        lines.Add($"{cam}: device {cfg.DeviceIndex} (camera {_cameraManager.GetSerialNumber(cfg.DeviceIndex) ?? "?"}) " +
                                  "- by enumeration position, serial number not saved yet");
                    }
                }
                else
                {
                    lines.Add($"{cam}: not assigned");
                }
            }
            foreach (var dup in _cameraSlots.Where(c => c.DeviceIndex >= 0).GroupBy(c => c.DeviceIndex).Where(g => g.Count() > 1))
                lines.Add($"WARNING: device {dup.Key} is assigned to {string.Join(" and ", dup.Select(c => $"CAM {c.Slot + 1}"))}");
            if (byPositionOnly)
                lines.Add("Camera serial numbers are not saved yet: click Start Stream and press Start once, so the " +
                          "camera assignment is kept across restarts.");
            CameraManager.LogStartup("Slot mapping: " + string.Join(" | ", lines));
            return string.Join("\n", lines);
        }

        /// <summary>Per armed camera: the settings it runs with (read back from the camera) and where they came from.</summary>
        private string DescribeArmedCameras()
        {
            if (_cameraManager == null) return "";
            var lines = new List<string>();
            foreach (var cfg in _cameraSlots.Where(c => c.DeviceIndex >= 0))
            {
                string source = cfg.CameraSettings != null ? "camera_slots.json" : "camera's own values - NOT in camera_slots.json";
                lines.Add($"CAM {cfg.Slot + 1}: {CameraManager.DescribeSettings(_cameraManager.GetArmedSettings(cfg.Slot))}  [{source}]");
            }
            return string.Join("\n", lines);
        }

        /// <summary>
        /// After the operator confirmed the camera setup and the cameras were armed: complete camera_slots.json with
        /// the values each camera is running with, for every setting the file does not have yet. Values already in
        /// the file are never changed. From then on every start writes the same exposure / gain to every camera,
        /// instead of leaving a camera without settings on whatever it powered up with.
        /// </summary>
        private void SaveMissingCameraSettings()
        {
            if (_cameraManager == null) return;
            var added = new List<string>();
            foreach (var cfg in _cameraSlots.Where(c => c.DeviceIndex >= 0))
            {
                var cam = _cameraManager.GetArmedSettings(cfg.Slot);
                if (cam == null) continue;
                var target = cfg.CameraSettings ?? new CameraSettings();
                var filled = new List<string>();
                foreach (var prop in typeof(CameraSettings).GetProperties())
                {
                    if (prop.GetValue(target) == null && prop.GetValue(cam) is { } value)
                    {
                        prop.SetValue(target, value);
                        filled.Add(prop.Name);
                    }
                }
                if (filled.Count == 0) continue;
                cfg.CameraSettings = target;
                added.Add($"CAM {cfg.Slot + 1}: {string.Join(", ", filled)}");
            }
            if (added.Count == 0) return;
            try { CameraSlotConfig.Save(_cameraSlots); }
            catch (Exception ex)
            {
                DetailsText.Text += $"\nCould not save camera settings to {CameraSlotConfig.DefaultPath}: {ex.Message}";
                return;
            }
            CameraManager.LogStartup("camera_slots.json completed with the cameras' current values: " + string.Join(" | ", added));
            DetailsText.Text += $"\n\nCamera settings saved to {CameraSlotConfig.DefaultPath} (written to the cameras at every start) - check them:\n" +
                                string.Join("\n", _cameraSlots.Where(c => c.DeviceIndex >= 0)
                                    .Select(c => $"CAM {c.Slot + 1}: {CameraManager.DescribeSettings(c.CameraSettings)}"));
        }

        /// <summary>
        /// Auto-start trigger mode at app launch. Failures are non-fatal (logged to TriggerStatusText).
        /// </summary>
        private void AutoStartTrigger()
        {
            try
            {
                Debug.WriteLine("[MainWindow] AutoStartTrigger() starting...");
                StartTriggerMode();
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[MainWindow] AutoStartTrigger() failed: {ex.Message}");
                TriggerStatusText.Text = $"Auto-start failed: {ex.Message}";
                TriggerStatusText.Foreground = ErrorRed;
                DetailsText.Text += $"\n\nTRIGGER ERROR: {ex.Message}";
                MaskRCNNDetector.LogDiag($"[AutoStart] Trigger init failed: {ex}");
            }
        }

        /// <summary>
        /// Shared logic: initialize cameras, start streaming, start live-preview timer.
        /// Returns true if cameras started successfully.
        /// </summary>
        private async Task<bool> StartCameraStreamAsync(IProgress<string>? progress)
        {
            if (_isStreaming) return true;

            ApplyCameraSlotSelection();
            _cameraManager ??= new CameraManager();

            int found = await Task.Run(() => _cameraManager.Initialize());
            if (found == 0)
            {
                progress?.Report("No cameras found");
                return false;
            }

            string mapping = ResolveSlotDevices();
            ApplyCameraSlotSelection();
            var descriptions = _cameraManager.GetCameraDescriptions();
            DetailsText.Text = $"Found {found} camera(s):\n" + string.Join("\n", descriptions) + "\n" + mapping;

            await Task.Run(() => _cameraManager.StartHardwareTrigger(_cameraSlots, progress));

            _isStreaming = true;
            BtnStream.Content = "Stop Stream";
            BtnStream.Background = StreamStopRed;
            BtnAnalyze.IsEnabled = _service != null;

            progress?.Report(_service != null
                ? $"Model: ready  [{_service.ActiveProvider}]  ({_service.CurrentModel}) | Cameras ready"
                : "Cameras ready (no model)");
            return true;
        }

        /// <summary>
        /// Shared logic: load trigger config, connect Modbus, start TriggerService.
        /// Throws on failure.
        /// </summary>
        private void StartTriggerMode()
        {
            if (_triggerService?.IsRunning == true) return;

            Debug.WriteLine("[MainWindow] StartTriggerMode() starting...");
            var config = EnsureTriggerConfig();
            Debug.WriteLine($"[MainWindow] Trigger config loaded: mode={config.CommunicationMode}");
            
            ApplyCameraSlotSelection();

            // Initialize output service on a background thread to avoid UI blocking
            Debug.WriteLine("[MainWindow] Initializing output service on background thread...");
            Task.Run(() =>
            {
                try
                {
                    Debug.WriteLine("[MainWindow] Background: EnsureOutputService() starting...");
                    var outputTransport = EnsureOutputService();
                    Debug.WriteLine("[MainWindow] Background: EnsureOutputService() complete");

                    Dispatcher.BeginInvoke(() =>
                    {
                        Debug.WriteLine("[MainWindow] UI: Creating TriggerService...");
                        _triggerService = new TriggerService(
                            outputTransport, _cameraManager, _service, config, _cameraSlots,
                            result => Dispatcher.BeginInvoke(() => OnTriggerResult(result)),
                            frameSaver: _frameSaver);

                        // Only arm cameras if at least one slot has a valid device assigned.
                        bool anyCameraAssigned = _cameraSlots.Any(c => c.DeviceIndex >= 0);
                        if (_cameraManager != null && !_cameraManager.IsStreaming && anyCameraAssigned)
                        {
                            Debug.WriteLine("[MainWindow] UI: Starting cameras in HARDWARE TRIGGER mode...");
                            _cameraManager.StartHardwareTrigger(_cameraSlots);
                            _isStreaming = true;
                            DetailsText.Text += "\n\nCamera settings now (read back from the cameras):\n" + DescribeArmedCameras();
                        }
                        else
                        {
                            Debug.WriteLine($"[MainWindow] UI: Skipping hardware trigger arm — anyCameraAssigned={anyCameraAssigned}, IsStreaming={_cameraManager?.IsStreaming}");
                        }

                        Debug.WriteLine("[MainWindow] UI: Starting TriggerService...");
                        _triggerService.Start();

                        BtnTriggerStart.IsEnabled = false;
                        // BtnTriggerStop.IsEnabled = true; // Stop Trigger button disabled 2026-07-24 — see docs/fix-log.md
                        string transportStatus = string.Equals(config.CommunicationMode, "http", StringComparison.OrdinalIgnoreCase)
                            ? "HTTP outputs"
                            : ( _modbus?.IsConnected == true ? $"{config.ComPort} @ {config.BaudRate}" : "modbus outputs" );
                        TriggerStatusText.Text = $"Running [HW TRIGGER] — {transportStatus} | waiting for camera-triggered frames...";
                        TriggerStatusText.Foreground = ReadyGreen;

                        Debug.WriteLine("[MainWindow] Hardware trigger mode started.");
                    });
                }
                catch (Exception ex)
                {
                    Debug.WriteLine($"[MainWindow] Background thread error: {ex.Message}");
                    Dispatcher.BeginInvoke(() =>
                    {
                        TriggerStatusText.Text = $"Failed to initialize outputs: {ex.Message}";
                        TriggerStatusText.Foreground = ErrorRed;
                        DetailsText.Text += $"\n\nTRIGGER ERROR: {ex.Message}";
                    });
                }
            });
        }

        private void OnPollStatus(TriggerPollStatus poll)
        {
            if (poll.Success)
            {
                TriggerPollText.Text = $"READ OK | coil 3001={( poll.Coil1Value ? "HIGH" : "low" )}  " +
                    $"coil 3002={( poll.Coil2Value ? "HIGH" : "low" )}  [{DateTime.Now:HH:mm:ss}]";
                TriggerPollText.Foreground = poll.Coil1Value || poll.Coil2Value ? WarningAmber : DimGray;
            }
            else
            {
                string msg = poll.ErrorMessage ?? "unknown";
                string stage = poll.ConsecutiveFailures < 5
                    ? $"(flush at x5)"
                    : poll.ConsecutiveFailures < 15
                        ? $"(reconnect at x15)"
                        : $"(retrying reconnect)";
                TriggerPollText.Text = $"READ FAIL (x{poll.ConsecutiveFailures}) | {msg}  {stage}";
                TriggerPollText.Foreground = ErrorRed;
            }
        }

        /// <summary>Show the model the service started with (the saved choice) on the MODEL buttons without
        /// running a switch.</summary>
        private void RestoreModelButtons(string model)
        {
            _restoringModelButtons = true;
            try
            {
                BtnModel1.IsChecked = model == "Model 1";
                BtnModel2.IsChecked = model != "Model 1";
            }
            finally { _restoringModelButtons = false; }
        }

        private void Model1_Click(object sender, RoutedEventArgs e)
        {
            if (_restoringModelButtons) return;
            BtnModel2.IsChecked = false;
            BtnModel1.IsChecked = true;
            SwitchModel("Model 1");
        }

        private void Model2_Click(object sender, RoutedEventArgs e)
        {
            if (_restoringModelButtons) return;
            BtnModel1.IsChecked = false;
            BtnModel2.IsChecked = true;
            SwitchModel("Model 2");
        }

        private void Cam2_Click(object sender, RoutedEventArgs e)
        {
            Btn4Cam.IsChecked = false;
            Btn2Cam.IsChecked = true;
            SetCameraMode(2);
        }

        private void Cam4_Click(object sender, RoutedEventArgs e)
        {
            Btn2Cam.IsChecked = false;
            Btn4Cam.IsChecked = true;
            SetCameraMode(4);
        }

        private void SetCameraMode(int count)
        {
            _activeFrameCount = count;
            bool show4 = count == 4;
            CamBorder2.Visibility = show4 ? Visibility.Visible : Visibility.Collapsed;
            CamBorder3.Visibility = show4 ? Visibility.Visible : Visibility.Collapsed;
            BottomCamRow.Height = show4 ? new GridLength(1, GridUnitType.Star) : new GridLength(0);

            if (!show4)
            {
                _verdictLabels[2].Text = "";
                _verdictLabels[3].Text = "";
            }
        }

        private void UpdateCameraLabels()
        {
        if (_camLabels == null) return;
            for (int i = 0; i < FrameCount; i++)
            {
                var cfg = _cameraSlots[i];
                string trig = $"T{cfg.TriggerGroup}";
                _camLabels[i].Text = $"CAM {i + 1} [MRCNN] [{trig}]";
            }
        }

        private static CameraSlotConfig[] LoadOrDefaultSlots()
        {
            var saved = CameraSlotConfig.Load();
            CameraSlotConfig[] cfgs = saved is { Length: 4 }
                ? saved
                :
                [
                    new() { Slot = 0, TriggerGroup = 1, Detector = "MaskRCNN", CaptureDelayMs = 50 },
                    new() { Slot = 1, TriggerGroup = 2, Detector = "MaskRCNN", CaptureDelayMs = 50 },
                    new() { Slot = 2, TriggerGroup = 2, Detector = "MaskRCNN", SkipGeoMeasurement = true, CaptureDelayMs = 50 },
                    new() { Slot = 3, TriggerGroup = 2, Detector = "MaskRCNN", SkipGeoMeasurement = true, CaptureDelayMs = 50 },
                ];

            // Normalize slot-position invariants regardless of what an older
            // camera_slots.json on disk says:
            //   • slots 0/1 ALWAYS run geometric measurement (cam1 OpenCV / cam2 YOLO)
            //   • slots 2/3 are side-view cameras with no visible hole — resize-only,
            //     no geometric measurement under any circumstance.
            //   • Detector is always MaskRCNN.
            for (int i = 0; i < cfgs.Length; i++)
            {
                cfgs[i].Slot = i;
                cfgs[i].Detector = "MaskRCNN";
                cfgs[i].SkipGeoMeasurement = (i >= 2);
            }
            return cfgs;
        }

        private void UpdateCameraConfigSummary()
        {
            var lines = new List<string>();
            for (int i = 0; i < 4; i++)
            {
                var cfg = _cameraSlots[i];
                string dev = cfg.DeviceIndex >= 0
                    ? $"dev {cfg.DeviceIndex}" + (cfg.DeviceSerial != null ? $" ({cfg.DeviceSerial})" : "")
                    : (cfg.DeviceSerial != null ? $"MISSING ({cfg.DeviceSerial})" : "none");
                string geo = cfg.SkipGeoMeasurement ? "no-geo" : "geo";
                lines.Add($"CAM {i + 1}: {dev} | MRCNN | {geo} | T{cfg.TriggerGroup} | {cfg.CaptureDelayMs}ms");
            }
            int t1 = _cameraSlots.Count(c => c.DeviceIndex >= 0 && c.TriggerGroup == 1);
            int t2 = _cameraSlots.Count(c => c.DeviceIndex >= 0 && c.TriggerGroup == 2);
            lines.Add($"Trigger 1: {t1} cam(s)  •  Trigger 2: {t2} cam(s)");

            CameraConfigText.Text = string.Join("\n", lines);
        }

        private async void SwitchModel(string model)
        {
            if (_service == null) return;
            BtnAnalyze.IsEnabled = false;
            StatusText.Text = $"Switching to {model}...";
            VerdictText.Text = "LOADING...";
            VerdictText.Foreground = DimGray;
            VerdictBorder.Background = VerdictNeutralBg;

            var progress = new Progress<string>(status => StatusText.Text = status);
            await Task.Run(() => _service.SwitchModel(model, progress));

            // Remember the choice: RoboViz starts on it next time (before, it always started on Model 2).
            var uiState = UiState.Load();
            uiState.SelectedModel = _service.CurrentModel;
            uiState.Save();
            MaskRCNNDetector.LogDiag($"[UiState] Model switched to {_service.CurrentModel} (saved)");

            _mismatchShown = false;
            StatusText.Text = $"Model: ready  [{_service.ActiveProvider}]  ({_service.CurrentModel})";
            StatusText.Foreground = ReadyGreen;
            VerdictText.Text = "READY";
            VerdictText.Foreground = ReadyGreen;
            PopulateMetricsTable();
            UpdateCameraConfigSummary();
            BtnAnalyze.IsEnabled = _currentImage != null;
        }

        /// <summary>
        /// Camera health line on each tile (1 s timer): a camera that is disconnected / being re-opened, or that sent no
        /// frame for the latest part(s) of its trigger group while the other cameras did. Without it a stuck camera only
        /// showed as a tile whose image stopped changing. Dim "reconnected" note for 10 min after a re-open; hidden when OK.
        /// </summary>
        private void UpdateCameraHealth()
        {
            if (_camStatus == null) return;
            for (int i = 0; i < _camStatus.Length; i++)
            {
                string text = "";
                System.Windows.Media.Brush color = WarningAmber;
                try
                {
                    var st = _cameraManager?.GetSlotStatus(i);
                    var (missed, since) = _triggerService?.GetMissedParts(i) ?? (0, null);
                    if (st is { Armed: true } && st.State != "OK")
                    {
                        color = ErrorRed;
                        text = st.State switch
                        {
                            "DISCONNECTED" => $"CAM {i + 1} DISCONNECTED{(st.LastProblemAt is DateTime d ? $" at {d:HH:mm:ss}" : "")} - reconnecting",
                            "RECONNECTING" => $"CAM {i + 1} reconnecting (attempt {st.Attempt})...",
                            "RECONNECT FAILED" => $"CAM {i + 1} re-open failed (attempt {st.Attempt}): {st.LastProblem}" +
                                                  (st.NextAttemptAt is DateTime n ? $" - next try {n:HH:mm:ss}" : ""),
                            _ => $"CAM {i + 1} {st.State}",
                        };
                    }
                    else if (missed > 0)
                    {
                        text = $"NO FRAME from CAM {i + 1} in last {missed} part(s) since {since:HH:mm:ss}" +
                               (st?.NextAttemptAt != null ? " - reconnect requested" : "") +
                               " - parts decided by the other cameras";
                    }
                    else if (st is { Armed: true, LastReconnectAt: DateTime rc } && DateTime.Now - rc < TimeSpan.FromMinutes(10))
                    {
                        color = DimGray;
                        text = $"CAM {i + 1} reconnected {rc:HH:mm:ss}" + (st.Reconnects > 1 ? $" ({st.Reconnects}x since start)" : "");
                    }
                }
                catch
                {
                    text = "";
                }

                var tb = _camStatus[i];
                if (tb.Text != text) tb.Text = text;
                tb.Foreground = color;
                var vis = text.Length > 0 ? Visibility.Visible : Visibility.Collapsed;
                if (tb.Visibility != vis) tb.Visibility = vis;
            }
        }

        /// <summary>Text under a camera's tile. Geometry verdicts: why (failed metrics or "contour detection failed").
        /// Otherwise the Mask R-CNN part: top defect score + its mask area, how many patches were ignored as smaller
        /// than the min defect area, and a note when the ring was at the frame edge so geometry was not checked.</summary>
        private static string DefectSummary(InspectionResult r)
        {
            // The inspection threw: the PASS is the default, not a judgement of the part.
            if (r.PassedAfterError)
                return $"inspection error -> PASS by default: {r.ErrorMessage}";
            // Wrong model button: the tile says so first (the geometry was judged with the matching model's limits).
            string mismatch = r.ModelMismatch != null
                ? $"MODEL? ring = {r.JudgedWithModel} ({(r.JudgedWithModel == "Model 1" ? "Model 2" : "Model 1")} selected)"
                : "";
            if (r.VerdictFromGeo)
                return mismatch.Length > 0 ? $"{mismatch}  |  {string.Join(", ", r.FailReasons)}" : string.Join(", ", r.FailReasons);
            var parts = new List<string>();
            if (mismatch.Length > 0) parts.Add(mismatch);
            if (r.GeoSkippedReason != null) parts.Add(r.GeoSkippedReason);
            if (r.HasDefect)
            {
                int top = 0;
                for (int k = 1; k < r.Detections.Count; k++)
                    if (r.Detections[k].Score > r.Detections[top].Score) top = k;
                parts.Add($"defect {r.Detections[top].Score:P0}, {r.MaskPixelCounts[top]} px" +
                          (r.Detections.Count > 1 ? $" (+{r.Detections.Count - 1})" : ""));
            }
            if (r.IgnoredDetections.Count > 0)
                parts.Add($"{r.IgnoredDetections.Count} ignored < {r.MinDefectAreaPx} px " +
                          $"(top {r.IgnoredDetections.Max(d => d.Score):P0}, {r.IgnoredPixelCounts.Max()} px)");
            return string.Join("  |  ", parts);
        }

        /// <summary>Min defect area box: Enter or leaving the box applies the value to the running service
        /// (next Analyze / next part). Not saved - put the chosen value in trigger_config.json (MinDefectAreaPx).</summary>
        private void ApplyMinDefectArea()
        {
            if (_service == null) return;
            if (int.TryParse(TxtMinDefectArea.Text.Trim(), out int v) && v >= 0)
            {
                _service.MinDefectAreaPx = v;
                DetailsText.Text = v > 0
                    ? $"Defect filter: Mask R-CNN detections with a mask under {v} px (512x384) are ignored."
                    : "Defect filter off: every Mask R-CNN detection with score >= 0.5 counts.";
            }
            TxtMinDefectArea.Text = _service.MinDefectAreaPx.ToString();
        }

        private void TxtMinDefectArea_KeyDown(object sender, System.Windows.Input.KeyEventArgs e)
        {
            if (e.Key == System.Windows.Input.Key.Enter) ApplyMinDefectArea();
        }

        private void TxtMinDefectArea_LostFocus(object sender, RoutedEventArgs e) => ApplyMinDefectArea();

        private void PopulateMetricsTable(
            List<MetricEvalResult>? cam1Metrics = null,
            List<MetricEvalResult>? cam2Metrics = null)
        {
            if (_service == null) return;
            var t1 = _service.ThresholdsCam3001;
            var t2 = _service.ThresholdsCam3002;

            static MetricEvalResult? FindByKey(List<MetricEvalResult>? list, string key)
            {
                if (list == null) return null;
                foreach (var mr in list) if (mr.Key == key) return mr;
                return null;
            }

            var rows = new List<MetricRowViewModel>();
            foreach (var def in ThresholdConfig.MetricDefs)
            {
                string fmt = def.Decimals switch { 1 => "F1", 2 => "F2", 3 => "F3", _ => "F1" };
                string unit = string.IsNullOrEmpty(def.Unit) ? "" : $" ({def.Unit})";
                string catTag = def.VerdictCategory == "rework" ? "[R]" : "[X]";

                t1.TryGetValue(def.Key, out var th1);
                t2.TryGetValue(def.Key, out var th2);

                var er1 = FindByKey(cam1Metrics, def.Key);
                var er2 = FindByKey(cam2Metrics, def.Key);

                static string FormatDual(double? v1, double? v2, string f)
                {
                    string s1 = v1 is not null and < 9999 ? v1.Value.ToString(f) : "\u2014";
                    string s2 = v2 is not null and < 9999 ? v2.Value.ToString(f) : "\u2014";
                    return $"{s1}/{s2}";
                }

                // A camera with a result shows the limits that result was judged with (the other model's limits
                // when its ring matched the other model), so the colours and the limit columns agree.
                var row = new MetricRowViewModel
                {
                    Label = $"{catTag} {def.DisplayName}{unit}",
                    LoText = FormatDual(er1?.Lo ?? th1?.Lo, er2?.Lo ?? th2?.Lo, fmt),
                    HiText = FormatDual(er1?.Hi ?? th1?.Hi, er2?.Hi ?? th2?.Hi, fmt),
                };

                // Value 1 (CAM 1) — colored by its own pass/fail
                if (er1 != null)
                {
                    row.ValueText = er1.Value.ToString(fmt);
                    row.ValueColor = er1.Passed ? NormalGray : FailRed;
                }
                else
                {
                    row.ValueText = "\u2014";
                    row.ValueColor = DimGray;
                }

                // Value 2 (CAM 2) — colored by its own pass/fail
                if (er2 != null)
                {
                    row.Value2Text = er2.Value.ToString(fmt);
                    row.Value2Color = er2.Passed ? NormalGray : FailRed;
                }
                else
                {
                    row.Value2Text = "\u2014";
                    row.Value2Color = DimGray;
                }

                // Status: combined — FAIL if either camera failed; PASS only when both pass.
                // If one camera has no result, the other's status alone drives the column.
                bool? combined = (er1, er2) switch
                {
                    (null, null) => null,
                    (null, var b) => b!.Passed,
                    (var a, null) => a!.Passed,
                    (var a, var b) => a!.Passed && b!.Passed,
                };
                if (combined is null)
                {
                    row.StatusText = "\u2014";
                    row.StatusColor = DimGray;
                }
                else
                {
                    row.StatusText = combined.Value ? "PASS" : "FAIL";
                    row.StatusColor = combined.Value ? PassGreen : FailRed;
                }

                rows.Add(row);
            }
            MetricsPanel.ItemsSource = rows;
        }

        private void LoadImage_Click(object sender, RoutedEventArgs e)
        {
            var dlg = new OpenFileDialog
            {
                Filter = "BMP Images|*.bmp|All Images|*.bmp;*.jpg;*.jpeg;*.png;*.tiff|All Files|*.*",
                Title = "Select Washer Image"
            };

            if (dlg.ShowDialog() == true)
            {
                _currentImage?.Dispose();
                _currentImage = new Bitmap(dlg.FileName);

                var source = InspectionService.BitmapToBitmapSource(_currentImage);
                foreach (var img in _imageDisplays)
                    img.Source = source;

                BtnAnalyze.IsEnabled = _service != null;
                VerdictText.Text = "";
                VerdictBorder.Background = VerdictNeutralBg;
                CycleTimeText.Text = "";
                foreach (var lbl in _verdictLabels)
                    lbl.Text = "";
                foreach (var lbl in _scoreLabels)
                    lbl.Text = "";
                PopulateMetricsTable();
                DetailsText.Text = $"Loaded: {Path.GetFileName(dlg.FileName)}  " +
                                   $"({_currentImage.Width}x{_currentImage.Height})  x{_activeFrameCount} frames";
            }
        }

        private async void Stream_Click(object sender, RoutedEventArgs e)
        {
            if (_isStreaming)
            {
                // Stop trigger first if running
                if (_triggerService?.IsRunning == true)
                {
                    _triggerService.Stop();
                    _triggerService.Dispose();
                    _triggerService = null;
                    BtnTriggerStart.IsEnabled = true;
                    // BtnTriggerStop.IsEnabled = false; // Stop Trigger button disabled 2026-07-24 — see docs/fix-log.md
                    TriggerStatusText.Text = "Stopped (stream stopped)";
                    TriggerStatusText.Foreground = DimGray;
                    TriggerPollText.Text = "";
                }

                // Stop streaming
                _cameraManager?.StopStreaming();
                _isStreaming = false;
                BtnStream.Content = "Start Stream";
                BtnStream.Background = StreamPurple;
                StatusText.Text = _service != null
                    ? $"Model: ready  [{_service.ActiveProvider}]  ({_service.CurrentModel})"
                    : "Stream stopped";
                return;
            }

            try
            {
                // Enumerate cameras if not done yet
                _cameraManager ??= new CameraManager();
                int found = await Task.Run(() => _cameraManager.Initialize());

                // Pre-select the saved cameras in the dialog by serial number (their enumeration order may have changed).
                string mapping = ResolveSlotDevices();
                DetailsText.Text = mapping;

                var descriptions = _cameraManager.GetCameraDescriptions();
                if (found == 0)
                    descriptions = [];

                // Show Camera Setup Dialog
                var dialog = new CameraSetupDialog(descriptions, _cameraSlots) { Owner = this };
                if (dialog.ShowDialog() != true || dialog.ResultConfigs == null)
                    return;

                // Apply and persist the configuration. Each slot's camera is saved by serial number so the assignment
                // survives restarts even when the SDK enumerates the cameras in another order.
                _cameraSlots = dialog.ResultConfigs;
                foreach (var c in _cameraSlots)
                    c.DeviceSerial = c.DeviceIndex >= 0 ? _cameraManager.GetSerialNumber(c.DeviceIndex) : null;
                CameraManager.LogStartup("Camera setup confirmed: " + string.Join(" | ",
                    _cameraSlots.Select(c => $"CAM {c.Slot + 1} = {(c.DeviceIndex >= 0 ? $"device {c.DeviceIndex} serial {c.DeviceSerial ?? "?"}" : "none")}")));
                try { CameraSlotConfig.Save(_cameraSlots); }
                catch (Exception ex) { System.Diagnostics.Debug.WriteLine($"[Config] Save failed: {ex.Message}"); }
                ApplyCameraSlotSelection();

                UpdateCameraLabels();
                UpdateCameraConfigSummary();

                var progress = new Progress<string>(s => StatusText.Text = s);
                // Always start in hardware trigger mode — cameras capture only on 24V signal
                await Task.Run(() => _cameraManager.StartHardwareTrigger(_cameraSlots, progress));

                // Make camera_slots.json hold every camera's exposure / gain (only settings it does not have yet).
                DetailsText.Text += "\n\nCamera settings now (read back from the cameras):\n" + DescribeArmedCameras();
                SaveMissingCameraSettings();

                _isStreaming = true;
                BtnStream.Content = "Stop Stream";
                BtnStream.Background = StreamStopRed;
                BtnAnalyze.IsEnabled = _service != null;

                ((IProgress<string>)progress).Report(_service != null
                    ? $"Model: ready  [{_service.ActiveProvider}]  ({_service.CurrentModel}) | Cameras ready"
                    : "Cameras ready (no model)");

                // Auto-start trigger when manually starting stream
                AutoStartTrigger();
            }
            catch (Exception ex)
            {
                StatusText.Text = $"Camera error: {ex.Message}";
            }
        }

        private async void Analyze_Click(object sender, RoutedEventArgs e)
        {
            if (_service == null) return;

            // A loaded image always takes priority (user-initiated test).
            // Only fall back to live camera frames when no image is loaded.
            bool useCamera = _currentImage == null && _isStreaming && _cameraManager != null;
            if (!useCamera && _currentImage == null) return;

            BtnAnalyze.IsEnabled = false;

            int frameCount = _activeFrameCount;
            var detectors = _cameraSlots.Select(c => c.Detector).Distinct().ToArray();
            string detectorDesc = detectors.Length == 1 ? detectors[0] : string.Join(" + ", detectors);
            StatusText.Text = $"Analyzing {frameCount} frames ({detectorDesc})...";
            VerdictText.Text = "PROCESSING...";
            VerdictText.Foreground = WarningAmber;
            VerdictBorder.Background = VerdictNeutralBg;

            InspectionResult[] results = new InspectionResult[frameCount];
            long batchMs = 0;

            // Snapshot per-camera detector assignments for the background task
            var slotConfigs = _cameraSlots.ToArray();

            await Task.Run(() =>
            {
                // Same frame handling as the live (TriggerService) pipeline: frames stay in their native
                // pixel format (8bpp grey for Mono8) and are copied once. `new Bitmap(src)` would convert
                // every frame to 32bpp ARGB first (~13-23 ms each), which the live path no longer does.
                var copies = new Bitmap[frameCount];
                if (useCamera)
                {
                    // GetAllLatestFrames already returns deep copies that we own.
                    var frames = _cameraManager!.GetAllLatestFrames();
                    for (int i = 0; i < frames.Length; i++)
                    {
                        if (i < frameCount) copies[i] = frames[i] ?? new Bitmap(720, 720);
                        else frames[i]?.Dispose();
                    }
                    for (int i = 0; i < frameCount; i++)
                        copies[i] ??= new Bitmap(720, 720);
                }
                else
                {
                    for (int i = 0; i < frameCount; i++)
                        copies[i] = ImagePrep.DeepCopy(_currentImage!);
                }

                // One dedicated thread per camera, all started together, each running Inspect() (verdict only,
                // overlay excluded) exactly as TriggerService's per-camera workers do. The timer therefore
                // measures the same thing as the live "inspect" time: frame in -> verdict known.
                var threads = new Thread[frameCount];
                var batchSw = Stopwatch.StartNew();
                for (int n = 0; n < frameCount; n++)
                {
                    int i = n;
                    threads[i] = new Thread(() =>
                    {
                        // Use the camera's configured physical slot so the geometric method
                        // selection (Measure vs MeasureCam2) matches the trigger path.
                        try
                        {
                            results[i] = _service.Inspect(copies[i], slotConfigs[i].TriggerGroup,
                                slotConfigs[i].SkipGeoMeasurement, slotConfigs[i].Slot);
                        }
                        catch (Exception ex)
                        {
                            // Same rule as the live pipeline: a camera whose inspection throws passes (tile says why).
                            RuntimeLog.Write($"[Analyze] CAM {i + 1}: inspection FAILED - shown as PASS: {ex}");
                            results[i] = InspectionResult.PassAfterError($"Inspection failed: {ex.Message}");
                        }
                    })
                    { IsBackground = true, Name = $"AnalyzeWorker_CAM{slotConfigs[i].Slot + 1}" };
                    threads[i].Start();
                }
                foreach (var t in threads) t.Join();
                batchMs = batchSw.ElapsedMilliseconds;

                // Overlays are drawn after the verdicts, off the timed path (as in the live pipeline).
                Parallel.For(0, frameCount, i =>
                {
                    try { _service.BuildOverlay(results[i], copies[i], slotConfigs[i].Slot); }
                    catch (Exception ex)
                    {
                        Debug.WriteLine($"[Analyze] CAM {i + 1}: overlay failed: {ex.Message}");
                        results[i].OverlayImage = copies[i];
                    }
                });

                for (int i = 0; i < frameCount; i++)
                {
                    if (!ReferenceEquals(copies[i], results[i].OverlayImage))
                        copies[i].Dispose();
                }
            });

            UpdateAnalysisResults(results, batchMs);

            StatusText.Text = $"Model: ready  [{_service!.ActiveProvider}]  ({_service.CurrentModel})";
            StatusText.Foreground = ReadyGreen;
            ShowModelMismatch(results, Enumerable.Range(0, results.Length).Select(i => i < _cameraSlots.Length ? _cameraSlots[i].Slot : i).ToArray());
            BtnAnalyze.IsEnabled = true;
        }

        private void UpdateAnalysisResults(InspectionResult[] results, long batchMs)
        {
            int count = results.Length;
            bool showOverlay = ChkShowOverlay.IsChecked == true;

            for (int i = 0; i < count; i++)
            {
                var r = results[i];
                if (showOverlay && r.OverlayImage != null)
                    _imageDisplays[i].Source = InspectionService.BitmapToBitmapSource(r.OverlayImage);
                _verdictLabels[i].Text = r.Verdict;
                _verdictLabels[i].Foreground = VerdictColorMap.GetValueOrDefault(r.Verdict, NormalGray);
                _scoreLabels[i].Text = DefectSummary(r);
            }

            // Show READY in the banner (per-cam verdicts stay on each image tile)
            VerdictText.Text = "READY";
            VerdictText.Foreground = ReadyGreen;
            VerdictBorder.Background = VerdictNeutralBg;

            // Metric panel: show CAM 1 (slot 0) in "Value 1" and CAM 2 (slot 1) in "Value 2".
            // Slots 2/3 are skip-geo so they have no MetricResults to display here.
            List<MetricEvalResult>? cam1 = null, cam2 = null;
            for (int i = 0; i < count; i++)
            {
                var slot = i < _cameraSlots.Length ? _cameraSlots[i].Slot : i;
                if (slot == 0) cam1 = results[i].MetricResults;
                else if (slot == 1) cam2 = results[i].MetricResults;
            }
            PopulateMetricsTable(cam1, cam2);

            var timing = new System.Text.StringBuilder();
            timing.Append($"BATCH ({count} frames, verdict only - overlay excluded): {batchMs} ms total  |  ");
            timing.AppendLine($"Avg: {batchMs / count} ms/frame");
            for (int i = 0; i < count; i++)
            {
                if (i > 0) timing.Append("  |  ");
                timing.Append($"CAM {i + 1}: {results[i].TotalMs} ms");
            }
            CycleTimeText.Text = timing.ToString();

            // Write manual output coils using trigger_config.json.
            // Also mirror READY handshake behavior used by TriggerService:
            // READY=0 while processing manual output writes, READY=1 when done.
            var outputs = EnsureOutputService();
            var oc = EnsureTriggerConfig().OutputCoils;

            // Build slot→verdict map
            var verdicts = new Dictionary<int, string>();
            for (int i = 0; i < count; i++)
                verdicts[i] = results[i].Verdict;

            bool group1Used = _cameraSlots.Take(count).Any(c => c.TriggerGroup == 1);
            bool group2Used = _cameraSlots.Take(count).Any(c => c.TriggerGroup == 2);

            Task.Run(() =>
            {
                var activated = new List<string>();
                bool allOk = true;
                string? lastError = null;

                try
                {
                    Debug.WriteLine($"[Analyze] UpdateAnalysisResults: verdicts count={verdicts.Count}, group1Used={group1Used}, group2Used={group2Used}");
                    for (int i = 0; i < count; i++)
                        Debug.WriteLine($"[Analyze] Slot {i}: verdict='{verdicts.GetValueOrDefault(i, "NONE")}'");

                    if (group1Used) SetManualReadyOutput(outputs, OutputChannel.ReadyT1, ready: false, "T1");
                    if (group2Used) SetManualReadyOutput(outputs, OutputChannel.ReadyT2, ready: false, "T2");

                    // Sensor 3001 logic: CAM 1 (slot 0)
                    verdicts.TryGetValue(0, out string? cam1V);
                    Debug.WriteLine($"[Analyze] CAM 1 verdict: '{cam1V}'");
                    if (cam1V == "REWORK")
                    {
                        Debug.WriteLine($"[Analyze] CAM 1 REWORK -> activating Cam1Rework");
                        if (ActivateManualOutput(outputs, OutputChannel.Cam1Rework, oc.Cam1_ReworkDelayMs, oc.CoilOnDurationMs, out string? err))
                            activated.Add($"Cam1_Rework@{oc.Cam1_ReworkCoil}");
                        else { allOk = false; lastError = err; }
                    }
                    else if (cam1V == "REJECT")
                    {
                        Debug.WriteLine($"[Analyze] CAM 1 REJECT -> activating Cam1Reject");
                        if (ActivateManualOutput(outputs, OutputChannel.Cam1Reject, oc.Cam1_RejectDelayMs, oc.CoilOnDurationMs, out string? err))
                            activated.Add($"Cam1_Reject@{oc.Cam1_RejectCoil}");
                        else { allOk = false; lastError = err; }
                    }
                    else
                    {
                        Debug.WriteLine($"[Analyze] CAM 1 PASS or null -> no output");
                    }

                    // Sensor 3002 logic: CAM 2 (slot 1, top), CAM 3 (slot 2, side), CAM 4 (slot 3, side)
                    verdicts.TryGetValue(1, out string? cam2V);
                    verdicts.TryGetValue(2, out string? cam3V);
                    verdicts.TryGetValue(3, out string? cam4V);

                    Debug.WriteLine($"[Analyze] CAM 2 verdict: '{cam2V}', CAM 3 verdict: '{cam3V}', CAM 4 verdict: '{cam4V}'");

                    bool anyReject = cam2V == "REJECT" || cam3V == "REJECT" || cam4V == "REJECT";
                    bool cam2Rework = cam2V == "REWORK";
                    bool rejectPriority = !string.Equals(oc.ConflictPriority, "rework", StringComparison.OrdinalIgnoreCase);

                    if (rejectPriority)
                    {
                        if (anyReject)
                        {
                            Debug.WriteLine($"[Analyze] Reject priority + anyReject -> activating Cam234Reject");
                            if (ActivateManualOutput(outputs, OutputChannel.Cam234Reject, oc.Cam234_RejectDelayMs, oc.CoilOnDurationMs, out string? err))
                                activated.Add($"Cam234_Reject@{oc.Cam234_RejectCoil}");
                            else { allOk = false; lastError = err; }
                        }
                        else if (cam2Rework)
                        {
                            Debug.WriteLine($"[Analyze] Reject priority + cam2Rework -> activating Cam2Rework");
                            if (ActivateManualOutput(outputs, OutputChannel.Cam2Rework, oc.Cam2_ReworkDelayMs, oc.CoilOnDurationMs, out string? err))
                                activated.Add($"Cam2_Rework@{oc.Cam2_ReworkCoil}");
                            else { allOk = false; lastError = err; }
                        }
                        else
                        {
                            Debug.WriteLine($"[Analyze] Reject priority + all PASS -> no output");
                        }
                    }
                    else
                    {
                        // Rework priority (same rule as TriggerService.TryDecide): a CAM 2 REWORK makes the part
                        // REWORK - only the rework coil fires, even when CAM 3/4 (Mask R-CNN, which never says
                        // REWORK) report REJECT. Otherwise any REJECT fires the reject coil.
                        if (cam2Rework)
                        {
                            Debug.WriteLine($"[Analyze] Rework priority + cam2Rework -> activating Cam2Rework only");
                            if (ActivateManualOutput(outputs, OutputChannel.Cam2Rework, oc.Cam2_ReworkDelayMs, oc.CoilOnDurationMs, out string? err))
                                activated.Add($"Cam2_Rework@{oc.Cam2_ReworkCoil}");
                            else { allOk = false; lastError = err; }
                        }
                        else if (anyReject)
                        {
                            Debug.WriteLine($"[Analyze] Rework priority + anyReject -> activating Cam234Reject");
                            if (ActivateManualOutput(outputs, OutputChannel.Cam234Reject, oc.Cam234_RejectDelayMs, oc.CoilOnDurationMs, out string? err))
                                activated.Add($"Cam234_Reject@{oc.Cam234_RejectCoil}");
                            else { allOk = false; lastError = err; }
                        }
                        else
                        {
                            Debug.WriteLine($"[Analyze] Rework priority + all PASS -> no output");
                        }
                    }
                }
                finally
                {
                    if (group1Used) SetManualReadyOutput(outputs, OutputChannel.ReadyT1, ready: true, "T1");
                    if (group2Used) SetManualReadyOutput(outputs, OutputChannel.ReadyT2, ready: true, "T2");
                }

                string summary = activated.Count > 0 ? string.Join(", ", activated) : "no output needed";
                Dispatcher.BeginInvoke(() =>
                {
                    if (activated.Count > 0 && allOk)
                    {
                        ModbusStatusText.Text = $"Sent: {summary}";
                        ModbusStatusText.Foreground = ReadyGreen;
                    }
                    else if (activated.Count > 0)
                    {
                        ModbusStatusText.Text = $"Partial: {summary} | err: {lastError}";
                        ModbusStatusText.Foreground = ErrorRed;
                    }
                    else
                    {
                        ModbusStatusText.Text = $"All PASS — {summary}";
                        ModbusStatusText.Foreground = ReadyGreen;
                    }
                });
            });
        }

        private static void SetManualReadyOutput(OutputCommunicationService outputs, OutputChannel channel, bool ready, string label)
        {
            if (!outputs.Write(channel, ready))
            {
                Debug.WriteLine($"[Analyze] Ready_{label}={(ready ? 1 : 0)} write FAILED: {outputs.LastError}");
            }
            else
            {
                Debug.WriteLine($"[Analyze] Ready_{label}={(ready ? 1 : 0)} ({channel})");
            }
        }

        /// <summary>
        /// Activate a single output for manual Analyze testing: delay → ON → duration → OFF.
        /// Runs on a background thread (called inside Task.Run).
        /// </summary>
        private static bool ActivateManualOutput(OutputCommunicationService outputs, OutputChannel channel, int delayMs, int durationMs, out string? error)
        {
            try
            {
                if (delayMs > 0)
                    Thread.Sleep(delayMs);

                if (!outputs.Write(channel, true))
                {
                    error = $"Write ON failed: {outputs.LastError}";
                    return false;
                }

                Debug.WriteLine($"[Analyze] {channel} ON (delay={delayMs}ms)");

                if (durationMs > 0)
                    Thread.Sleep(durationMs);

                if (!outputs.Write(channel, false))
                {
                    error = $"Write OFF failed: {outputs.LastError}";
                    return false;
                }

                Debug.WriteLine($"[Analyze] {channel} OFF (held {durationMs}ms)");
                error = null;
                return true;
            }
            catch (Exception ex)
            {
                error = $"{channel} exception: {ex.Message}";
                return false;
            }
        }

        private void ChkAutoStart_Changed(object sender, RoutedEventArgs e)
        {
            if (ChkAutoStart.IsChecked == true)
                App.RegisterAutoStart();
            else
                App.RemoveAutoStart();
        }

        private void ChkSaveFrames_Changed(object sender, RoutedEventArgs e)
        {
            _frameSaver.Enabled = ChkSaveFrames.IsChecked == true;
            ChkSaveFrames.ToolTip = _frameSaver.RootFolder;
            MaskRCNNDetector.LogDiag($"[FrameSaver] {(_frameSaver.Enabled ? "ON" : "OFF")} -> {_frameSaver.RootFolder}");
        }

        protected override void OnClosed(EventArgs e)
        {
            _triggerService?.Dispose();
            _frameSaver.Dispose(); // flush queued frames (up to 5 s)
            _outputService?.Dispose();
            _cameraManager?.Dispose();
            _modbus?.Dispose();
            _service?.Dispose();
            _currentImage?.Dispose();
            base.OnClosed(e);
        }

        // ─── Modbus RS-485 ─────────────────────────────────────────────

        private void CmbComPort_DropDownOpened(object sender, EventArgs e)
        {
            var current = CmbComPort.SelectedItem as string;
            CmbComPort.Items.Clear();
            foreach (var port in ModbusService.GetAvailablePorts())
                CmbComPort.Items.Add(port);
            if (current != null && CmbComPort.Items.Contains(current))
                CmbComPort.SelectedItem = current;
            else if (CmbComPort.Items.Count > 0)
                CmbComPort.SelectedIndex = 0;
        }

        private void ModbusConnect_Click(object sender, RoutedEventArgs e)
        {
            string? comPort = CmbComPort.SelectedItem as string;
            if (string.IsNullOrEmpty(comPort))
            {
                ModbusStatusText.Text = "Select a COM port";
                ModbusStatusText.Foreground = WarningAmber;
                return;
            }

            var baudItem = CmbBaudRate.SelectedItem as ComboBoxItem;
            int baudRate = int.TryParse(baudItem?.Content?.ToString(), out var br) ? br : 9600;
            byte slaveId = byte.TryParse(TxtSlaveId.Text.Trim(), out var sid) ? sid : (byte)1;

            _modbus ??= new ModbusService();
            bool ok = _modbus.Connect(comPort, baudRate, slaveId);

            if (ok)
            {
                ModbusStatusText.Text = $"Connected: {comPort} @ {baudRate}";
                ModbusStatusText.Foreground = ReadyGreen;
                ModbusConnectionDot.Fill = PassGreen;
                BtnModbusConnect.IsEnabled = false;
                BtnModbusDisconnect.IsEnabled = true;
            }
            else
            {
                ModbusStatusText.Text = $"Failed: {_modbus.LastError}";
                ModbusStatusText.Foreground = ErrorRed;
                ModbusConnectionDot.Fill = FailRed;
            }
        }

        private void ModbusDisconnect_Click(object sender, RoutedEventArgs e)
        {
            _modbus?.Disconnect();
            ModbusStatusText.Text = "Disconnected";
            ModbusStatusText.Foreground = DimGray;
            ModbusConnectionDot.Fill = DimGray;
            BtnModbusConnect.IsEnabled = true;
            BtnModbusDisconnect.IsEnabled = false;
        }

        // ─── Modbus Trigger Mode ──────────────────────────────────────

        private void TriggerStart_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                StartTriggerMode();
            }
            catch (Exception ex)
            {
                TriggerStatusText.Text = $"Failed: {ex.Message}";
                TriggerStatusText.Foreground = ErrorRed;
            }
        }

        // Stop Trigger button disabled 2026-07-24 (see docs/fix-log.md) — this handler is
        // now unreachable from the UI, kept only so the Stop Trigger flow can be restored
        // by uncommenting the button in MainWindow.xaml.
        private void TriggerStop_Click(object sender, RoutedEventArgs e)
        {
            _triggerService?.Stop();
            _triggerService?.Dispose();
            _triggerService = null;
            BtnTriggerStart.IsEnabled = true;
            // BtnTriggerStop.IsEnabled = false; // Stop Trigger button disabled 2026-07-24 — see docs/fix-log.md
            TriggerStatusText.Text = "Stopped";
            TriggerStatusText.Foreground = DimGray;
            TriggerPollText.Text = "";
        }

        /// <summary>
        /// Status line warning while parts look like the other part model (wrong MODEL button). Those parts are judged
        /// with the matching model's limits meanwhile; the warning stays until the model is switched or a measured
        /// part matches the selected model again.
        /// </summary>
        private void ShowModelMismatch(InspectionResult[] results, int[] slots)
        {
            if (_service == null) return;
            int k = Array.FindIndex(results, r => r.ModelMismatch != null);
            if (k >= 0)
            {
                int slot = k < slots.Length ? slots[k] : k;
                StatusText.Text = $"WARNING: CAM {slot + 1} {results[k].ModelMismatch} - click {results[k].JudgedWithModel}";
                StatusText.Foreground = WarningAmber;
                _mismatchShown = true;
                return;
            }
            // Cleared only by a part that was measured with the selected model's limits (not by side views / edge rings).
            if (_mismatchShown && results.Any(r => r.JudgedWithModel == _service.CurrentModel))
            {
                _mismatchShown = false;
                StatusText.Text = $"Model: ready  [{_service.ActiveProvider}]  ({_service.CurrentModel})";
                StatusText.Foreground = ReadyGreen;
            }
        }

        private void OnTriggerResult(TriggerResultEvent evt)
        {
            string pair = evt.Type == TriggerType.Trigger1 ? "Trigger 1" : "Trigger 2";

            // Trigger-only mode (no cameras/model): just show that the coil fired
            if (evt.Results.Length == 0)
            {
                TriggerStatusText.Text = $"{pair}: TRIGGERED | {evt.ModbusError ?? "signal only"}";
                TriggerStatusText.Foreground = WarningAmber;
                return;
            }

            // Display frozen inspection results (always show overlay image from inference)
            bool showOverlay = ChkShowOverlay.IsChecked == true;

            for (int i = 0; i < evt.Results.Length && i < evt.Slots.Length; i++)
            {
                int slot = evt.Slots[i];
                if (slot < 0 || slot >= _imageDisplays.Length) continue;
                var r = evt.Results[i];

                // Always display the result image (frozen frame after inference)
                if (r.OverlayImage != null)
                {
                    _imageDisplays[slot].Source = InspectionService.BitmapToBitmapSource(
                        showOverlay ? r.OverlayImage : r.OverlayImage);
                }

                _verdictLabels[slot].Text = r.Verdict;
                _verdictLabels[slot].Foreground = VerdictColorMap.GetValueOrDefault(r.Verdict, NormalGray);
                _scoreLabels[slot].Text = DefectSummary(r);
            }

            // Update metrics table from first result
            if (evt.Results.Length > 0)
            {
                List<MetricEvalResult>? cam1 = null, cam2 = null;
                for (int i = 0; i < evt.Results.Length && i < evt.Slots.Length; i++)
                {
                    int slot = evt.Slots[i];
                    if (slot == 0) cam1 = evt.Results[i].MetricResults;
                    else if (slot == 1) cam2 = evt.Results[i].MetricResults;
                }
                PopulateMetricsTable(cam1, cam2);
            }

            ShowModelMismatch(evt.Results, evt.Slots);

            string modbusInfo = evt.ModbusWriteOk
                ? $"coils: {evt.CoilsActivated}"
                : (evt.CoilsActivated != null ? $"coil error: {evt.ModbusError}" : (evt.ModbusError ?? "no coil needed"));
            string verdicts = string.Join("/", evt.Results.Select(r => r.Verdict));
            string saveInfo = _frameSaver.Enabled
                ? $" | saved {_frameSaver.SavedCount}, dropped {_frameSaver.DroppedCount}"
                : "";
            TriggerStatusText.Text =
                $"{pair}: {verdicts} | {evt.BatchMs}ms" +
                (evt.CaptureToVerdictMs is double c2v ? $" (part under camera -> verdict {c2v:F0}ms)" : "") +
                $" | {modbusInfo}{saveInfo}";
            TriggerStatusText.Foreground = ReadyGreen;
        }
    }
}
