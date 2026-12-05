using System;
using System.IO;
using System.Windows;
using System.Windows.Threading;
using Microsoft.Win32;

namespace RoboViz
{
    /// <summary>
    /// Interaction logic for App.xaml
    /// </summary>
    public partial class App : Application
    {
        protected override void OnStartup(StartupEventArgs e)
        {
            base.OnStartup(e);

            DispatcherUnhandledException += OnDispatcherUnhandledException;
            AppDomain.CurrentDomain.UnhandledException += OnUnhandledException;
            TaskScheduler.UnobservedTaskException += OnUnobservedTaskException;

            // Auto-start: only re-register if already enabled (preserves user's toggle choice)
            if (IsAutoStartEnabled())
                RegisterAutoStart();
        }

        private void OnDispatcherUnhandledException(object sender, DispatcherUnhandledExceptionEventArgs e)
        {
            LogCrash("DispatcherUnhandled", e.Exception);
            RuntimeLog.Write($"[App] Unhandled UI exception (see crash.log): {e.Exception.Message}");
            MessageBox.Show(e.Exception.ToString(), "Unhandled UI Exception", MessageBoxButton.OK, MessageBoxImage.Error);
            e.Handled = true;
        }

        /// <summary>
        /// An exception nothing caught, on any thread. The runtime ends the process once this handler returns.
        /// Until 2026-12-05 this showed a MessageBox on the failing thread: on a camera grab thread or a worker that
        /// blocked the thread behind a box that often sat behind the main window, so that camera froze while the others
        /// ran on, until the box was closed or the program restarted. Now it only logs (crash.log and runtime.log) and
        /// shows the box only when it is on the UI thread.
        /// </summary>
        private static void OnUnhandledException(object sender, UnhandledExceptionEventArgs e)
        {
            var ex = e.ExceptionObject as Exception;
            string thread = $"thread {Environment.CurrentManagedThreadId} '{System.Threading.Thread.CurrentThread.Name}'";
            LogCrash($"AppDomainUnhandled on {thread}, terminating={e.IsTerminating}", ex ?? new Exception(e.ExceptionObject?.ToString()));
            RuntimeLog.Write($"[App] FATAL unhandled exception on {thread} - the program ends (see crash.log): {ex?.Message ?? e.ExceptionObject}");

            bool onUiThread = false;
            try { onUiThread = Current?.Dispatcher.CheckAccess() == true; } catch { }
            if (onUiThread && ex != null)
                MessageBox.Show(ex.ToString(), "Fatal Exception", MessageBoxButton.OK, MessageBoxImage.Error);
        }

        private static void OnUnobservedTaskException(object? sender, UnobservedTaskExceptionEventArgs e)
        {
            LogCrash("UnobservedTask", e.Exception);
            e.SetObserved();
        }

        private static void LogCrash(string source, Exception ex)
        {
            try
            {
                string logPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "crash.log");
                string entry = $"[{DateTime.Now:O}] [{source}] {ex}\n";
                File.AppendAllText(logPath, entry);
            }
            catch { }
        }

        private const string AutoStartKey = @"Software\Microsoft\Windows\CurrentVersion\Run";
        private const string AutoStartName = "RoboViz";

        public static void RegisterAutoStart()
        {
            try
            {
                string exePath = Environment.ProcessPath ?? "";
                if (string.IsNullOrEmpty(exePath)) return;

                using var key = Registry.CurrentUser.OpenSubKey(AutoStartKey, writable: true);
                key?.SetValue(AutoStartName, $"\"{exePath}\"");
            }
            catch { }
        }

        public static void RemoveAutoStart()
        {
            try
            {
                using var key = Registry.CurrentUser.OpenSubKey(AutoStartKey, writable: true);
                key?.DeleteValue(AutoStartName, throwOnMissingValue: false);
            }
            catch { }
        }

        public static bool IsAutoStartEnabled()
        {
            try
            {
                using var key = Registry.CurrentUser.OpenSubKey(AutoStartKey, writable: false);
                return key?.GetValue(AutoStartName) != null;
            }
            catch { return false; }
        }
    }
}
