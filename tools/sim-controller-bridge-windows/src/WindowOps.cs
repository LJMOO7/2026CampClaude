// Finding, moving and focusing other apps' windows, for window layouts.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Windows.Forms;

namespace SimControllerBridge
{
  class LiveWindow : OpenWindow
  {
    public Win32.RECT Frame;   // the visible frame, without Windows' invisible resize borders
  }

  static class WindowOps
  {
    static readonly string[] shellClasses = { "Progman", "WorkerW", "Shell_TrayWnd", "Shell_SecondaryTrayWnd" };

    // Other apps' ordinary windows: visible, titled, not minimized, not tiny,
    // not tool windows or hidden (cloaked) Store app windows.
    public static List<LiveWindow> OpenWindows()
    {
      var result = new List<LiveWindow>();
      uint own = (uint)Process.GetCurrentProcess().Id;
      var apps = new Dictionary<uint, string>();
      Win32.EnumWindows((h, _) =>
      {
        if (!Win32.IsWindowVisible(h) || Win32.IsIconic(h)) return true;
        long ex = Win32.GetWindowLongPtr(h, Win32.GWL_EXSTYLE).ToInt64();
        if ((ex & Win32.WS_EX_TOOLWINDOW) != 0 || (ex & Win32.WS_EX_NOACTIVATE) != 0) return true;
        if (Win32.GetWindow(h, Win32.GW_OWNER) != IntPtr.Zero && (ex & Win32.WS_EX_APPWINDOW) == 0) return true;
        int cloaked;
        if (Win32.DwmGetWindowAttribute(h, Win32.DWMWA_CLOAKED, out cloaked, 4) == 0 && cloaked != 0) return true;
        if (shellClasses.Contains(Win32.ClassName(h))) return true;
        var title = Win32.WindowTitle(h);
        if (title.Length == 0) return true;
        uint pid;
        Win32.GetWindowThreadProcessId(h, out pid);
        if (pid == own) return true;
        var frame = VisibleFrame(h);
        if (frame.Right - frame.Left < 100 || frame.Bottom - frame.Top < 100) return true;
        string app;
        if (!apps.TryGetValue(pid, out app))
        {
          var path = Win32.ProcessPath(pid);
          app = path.Length > 0 ? Path.GetFileNameWithoutExtension(path) : SafeProcessName(pid);
          apps[pid] = app;
        }
        result.Add(new LiveWindow { App = app, Title = title, Handle = h, Frame = frame });
        return true;
      }, IntPtr.Zero);
      return result;
    }

    static string SafeProcessName(uint pid)
    {
      try { return Process.GetProcessById((int)pid).ProcessName; } catch (Exception) { return "?"; }
    }

    static Win32.RECT VisibleFrame(IntPtr h)
    {
      Win32.RECT r;
      if (Win32.DwmGetWindowAttribute(h, Win32.DWMWA_EXTENDED_FRAME_BOUNDS, out r, 16) == 0) return r;
      Win32.GetWindowRect(h, out r);
      return r;
    }

    public static SavedWindow ToSaved(LiveWindow w)
    {
      return new SavedWindow
      {
        App = w.App, Title = w.Title, X = w.Frame.Left, Y = w.Frame.Top,
        Width = w.Frame.Right - w.Frame.Left, Height = w.Frame.Bottom - w.Frame.Top,
      };
    }

    // Moves a window so its visible frame lands on the saved spot. Returns false
    // when Windows refuses (e.g. the window belongs to an app run as administrator).
    public static bool Move(IntPtr h, SavedWindow to)
    {
      if (Win32.IsZoomed(h) || Win32.IsIconic(h)) Win32.ShowWindow(h, Win32.SW_RESTORE);
      // Windows 10/11 windows have invisible resize borders around the visible frame.
      Win32.RECT outer, visible;
      Win32.GetWindowRect(h, out outer);
      visible = VisibleFrame(h);
      int l = visible.Left - outer.Left, t = visible.Top - outer.Top;
      int r = outer.Right - visible.Right, b = outer.Bottom - visible.Bottom;
      int x = (int)Math.Round(to.X) - l, y = (int)Math.Round(to.Y) - t;
      int w = (int)Math.Round(to.Width) + l + r, hgt = (int)Math.Round(to.Height) + t + b;
      const uint flags = Win32.SWP_NOZORDER | Win32.SWP_NOACTIVATE;
      // Twice: a window moving to a screen with a different scale resizes itself
      // on the first move.
      bool ok = Win32.SetWindowPos(h, IntPtr.Zero, x, y, w, hgt, flags);
      Win32.SetWindowPos(h, IntPtr.Zero, x, y, w, hgt, flags);
      return ok;
    }

    // Brings a window to the front and gives it the keyboard. Windows only lets
    // the app in front do that, so borrow its input queue for the moment.
    public static void Focus(IntPtr h)
    {
      if (Win32.IsIconic(h)) Win32.ShowWindow(h, Win32.SW_RESTORE);
      var front = Win32.GetForegroundWindow();
      uint pid;
      uint frontThread = Win32.GetWindowThreadProcessId(front, out pid);
      uint me = Win32.GetCurrentThreadId();
      bool attached = frontThread != 0 && frontThread != me && Win32.AttachThreadInput(me, frontThread, true);
      Win32.BringWindowToTop(h);
      Win32.SetForegroundWindow(h);
      if (attached) Win32.AttachThreadInput(me, frontThread, false);
    }

    // Focuses each window in turn, 0.15 s apart, so the last one ends up in front.
    public static void FocusInOrder(List<IntPtr> windows)
    {
      if (windows.Count == 0) return;
      int n = 0;
      var timer = new Timer { Interval = 150 };
      Focus(windows[n++]);
      timer.Tick += (s, e) =>
      {
        if (n >= windows.Count) { timer.Stop(); timer.Dispose(); return; }
        Focus(windows[n++]);
      };
      timer.Start();
    }
  }
}
