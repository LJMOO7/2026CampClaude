// Sim Controller Bridge for Windows: feeds game controllers and the keyboard
// into a WPILib robot simulator, and acts as its Driver Station. The Windows
// version of tools/sim-controller-bridge (macOS); same settings and features.
//
// Its system tray icon opens a pop-up with everything the macOS menu bar menu
// has. Settings and window layouts live in %APPDATA%\Sim Controller Bridge.
//
// The robot project must enable the WebSocket server, e.g. in build.gradle:
//   wpi.sim.addWebsocketsServer().defaultEnabled = true
// In the sim GUI, click DS > "Turn off DS": the GUI's own Driver Station
// rewrites every joystick on every frame, which would erase this app's input.
//
// Build (from macOS or Linux with Mono): tools/sim-controller-bridge-windows/build.sh

using System;
using System.IO;
using System.Threading;
using System.Windows.Forms;

namespace SimControllerBridge
{
  static class Program
  {
    [STAThread]
    static void Main(string[] args)
    {
      // Real pixel coordinates on every monitor, for window layouts.
      try { if (Win32.SetProcessDpiAwarenessContext(Win32.DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2) == IntPtr.Zero) Win32.SetProcessDPIAware(); }
      catch (EntryPointNotFoundException) { Win32.SetProcessDPIAware(); }

      bool first;
      using (var single = new Mutex(true, "Local\\SimControllerBridge", out first))
      {
        if (!first) { PopupForm.ShowRunningCopy(); return; }

        Application.EnableVisualStyles();
        Application.SetCompatibleTextRenderingDefault(false);
        Application.ThreadException += (s, e) => Crash(e.Exception);
        AppDomain.CurrentDomain.UnhandledException += (s, e) => Crash(e.ExceptionObject as Exception);

        // Events from the simulator connection come back on this (the UI) thread.
        SynchronizationContext.SetSynchronizationContext(new WindowsFormsSynchronizationContext());
        var bridge = new Bridge(args);
        var popup = new PopupForm(bridge);
        bridge.Start();
        popup.ShowTrayIcon();
        Application.Run(popup);
      }
    }

    static void Crash(Exception e)
    {
      try { File.AppendAllText(Path.Combine(Bridge.Folder, "bridge.log"), "Error: " + e + Environment.NewLine); } catch (Exception) { }
      MessageBox.Show("Sim Controller Bridge hit an error:\n\n" + (e == null ? "unknown" : e.Message) +
        "\n\nDetails are in " + Path.Combine(Bridge.Folder, "bridge.log"), Bridge.AppName, MessageBoxButtons.OK, MessageBoxIcon.Error);
    }
  }

  // Build-time helper: writes the app icon (.ico) for the exe. Run by build.sh with Mono.
  static class MakeIcon
  {
    public static int Run(string path)
    {
      File.WriteAllBytes(path, Icons.IcoBytes(IconState.Enabled));
      return 0;
    }
  }
}
