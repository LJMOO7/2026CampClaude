// The app's window: the macOS menu bar menu, as a dark pop-up that opens when
// you click the app's icon in the system tray (by the clock, or under the ^
// arrow) and hides again when you click elsewhere.
// PopupPainter draws it; this class handles the window, the mouse and menus.

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace SimControllerBridge
{
  class PopupForm : Form
  {
    readonly Bridge bridge;
    readonly Dictionary<IconState, Icon> icons = new Dictionary<IconState, Icon>();
    IconState? shownIcon;
    readonly NotifyIcon tray = new NotifyIcon();
    DateTime hiddenAt = DateTime.MinValue;
    bool allowShow;
    bool menuOpen;
    readonly Timer refresh = new Timer { Interval = 200 };
    readonly WindowChooser chooser;
    readonly JoysticksWindow joysticks;
    readonly List<Hit> hits = new List<Hit>();
    string hover;
    PopupModel model = new PopupModel();
    float scale = 1;
    int? anchorBottom;

    [DllImport("dwmapi.dll")] static extern int DwmSetWindowAttribute(IntPtr hwnd, int attr, ref int value, int size);
    [DllImport("user32.dll")] static extern int GetDpiForWindow(IntPtr hwnd);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)] static extern int RegisterWindowMessage(string name);
    [DllImport("user32.dll")] static extern bool PostMessage(IntPtr hwnd, int msg, IntPtr wParam, IntPtr lParam);

    // Opening the app a second time posts this, so the running copy shows itself.
    static readonly int ShowMessage = RegisterWindowMessage("SimControllerBridge.Show");
    public static void ShowRunningCopy() { PostMessage((IntPtr)0xFFFF, ShowMessage, IntPtr.Zero, IntPtr.Zero); }

    public PopupForm(Bridge bridge)
    {
      this.bridge = bridge;
      chooser = new WindowChooser(bridge);
      joysticks = new JoysticksWindow(bridge);
      foreach (IconState s in Enum.GetValues(typeof(IconState))) icons[s] = Icons.Make(s);

      Text = Bridge.AppName;
      FormBorderStyle = FormBorderStyle.None;
      ShowInTaskbar = false;
      StartPosition = FormStartPosition.Manual;
      TopMost = true;
      KeyPreview = true;
      BackColor = Theme.Bg;
      DoubleBuffered = true;
      SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);

      tray.MouseUp += (s, e) => { if (e.Button == MouseButtons.Left || e.Button == MouseButtons.Right) TogglePopup(); };
      refresh.Tick += (s, e) => RefreshModel();
      bridge.Changed += UpdateIcon;
      UpdateIcon();
      RefreshModel();
    }

    // --- Tray pop-up behavior

    protected override CreateParams CreateParams
    {
      get
      {
        var cp = base.CreateParams;
        cp.ClassStyle |= 0x20000;        // CS_DROPSHADOW
        cp.ExStyle |= 0x80;              // WS_EX_TOOLWINDOW: no taskbar button or Alt+Tab entry
        return cp;
      }
    }

    // The window starts hidden; only the tray icon shows until it's clicked.
    protected override void SetVisibleCore(bool value)
    {
      if (!allowShow) { value = false; if (!IsHandleCreated) CreateHandle(); }
      base.SetVisibleCore(value);
    }

    protected override void OnHandleCreated(EventArgs e)
    {
      base.OnHandleCreated(e);
      // Rounded corners on Windows 11 (Windows 10 ignores it).
      int round = 2;
      try { DwmSetWindowAttribute(Handle, 33, ref round, 4); } catch (Exception) { }
      scale = WindowScale();
      FitSize();
    }

    // Shows the tray icon; the first time, a note says where it went.
    public void ShowTrayIcon()
    {
      tray.Visible = true;
      var marker = System.IO.Path.Combine(Bridge.Folder, "tray-note-shown");
      if (System.IO.File.Exists(marker)) return;
      try { System.IO.File.WriteAllText(marker, ""); } catch (Exception) { }
      tray.ShowBalloonTip(8000, Bridge.AppName, "Running in the system tray. Click its icon by the clock (or under the ^ arrow) to open it.", ToolTipIcon.Info);
    }

    void TogglePopup()
    {
      // A click on the icon while the pop-up is open first hides it (it loses
      // focus); don't bring it straight back.
      if (Visible || (DateTime.Now - hiddenAt).TotalMilliseconds < 300) { HidePopup(); return; }
      ShowPopup(nearCursor: true);
    }

    void ShowPopup(bool nearCursor)
    {
      allowShow = true;
      RefreshModel();
      FitSize();
      Place(nearCursor);
      Show();
      Activate();
      Win32.SetForegroundWindow(Handle);
      refresh.Start();
    }

    // Moved to a screen with a different scale (WM_DPICHANGED).
    protected override void WndProc(ref Message m)
    {
      if (m.Msg == ShowMessage && ShowMessage != 0) { ShowPopup(nearCursor: false); return; }
      base.WndProc(ref m);
      if (m.Msg == 0x02E0)
      {
        scale = (m.WParam.ToInt64() & 0xFFFF) / 96f;
        FitSize();
        Invalidate();
      }
    }

    float WindowScale()
    {
      try { int dpi = GetDpiForWindow(Handle); if (dpi > 0) return dpi / 96f; } catch (Exception) { }
      using (var g = CreateGraphics()) return g.DpiX / 96f;
    }

    protected override void OnDeactivate(EventArgs e)
    {
      base.OnDeactivate(e);
      if (hover != null) { hover = null; Invalidate(); }
      if (!menuOpen) BeginInvoke((Action)HidePopup);
    }

    protected override void OnKeyDown(KeyEventArgs e)
    {
      base.OnKeyDown(e);
      if (e.KeyCode == System.Windows.Forms.Keys.Escape) HidePopup();
    }

    protected override void OnFormClosing(FormClosingEventArgs e)
    {
      base.OnFormClosing(e);
      refresh.Stop();
      tray.Visible = false;
      tray.Dispose();
      bridge.ShutDown();
    }

    void HidePopup()
    {
      if (!Visible) return;
      Hide();
      hiddenAt = DateTime.Now;
      refresh.Stop();
    }

    // Hides the pop-up, then does something (like opening a dialog) once it's gone.
    void HideThen(Action a)
    {
      HidePopup();
      BeginInvoke(a);
    }

    // Next to the taskbar, by the tray icon (or the bottom-right corner).
    void Place(bool nearCursor)
    {
      var cursor = Cursor.Position;
      var screen = nearCursor ? Screen.FromPoint(cursor) : Screen.PrimaryScreen;
      var wa = screen.WorkingArea;
      var b = screen.Bounds;
      int gap = (int)(12 * scale);
      int x, y;
      if (!nearCursor) { x = wa.Right - Width - gap; y = wa.Bottom - Height - gap; }
      else if (wa.Top > b.Top) { x = cursor.X - Width / 2; y = wa.Top + gap; }               // taskbar at the top
      else if (wa.Left > b.Left) { x = wa.Left + gap; y = cursor.Y - Height / 2; }           // on the left
      else if (wa.Right < b.Right) { x = wa.Right - Width - gap; y = cursor.Y - Height / 2; } // on the right
      else { x = cursor.X - Width / 2; y = wa.Bottom - Height - gap; }                       // at the bottom
      x = Math.Max(wa.Left + gap, Math.Min(x, wa.Right - Width - gap));
      y = Math.Max(wa.Top + gap, Math.Min(y, wa.Bottom - Height - gap));
      Location = new Point(x, y);
      // Grow upward when it sits on a bottom taskbar, so it stays next to it.
      anchorBottom = y + Height >= wa.Bottom - gap - 1 ? wa.Bottom - gap : (int?)null;
    }

    // Sizes the window to what the painter draws.
    void FitSize()
    {
      float h;
      using (var bmp = new Bitmap(1, 1))
      using (var g = Graphics.FromImage(bmp))
        h = PopupPainter.Paint(g, model, null, new List<Hit>());
      var size = new Size((int)Math.Ceiling(PopupPainter.Width * scale), (int)Math.Ceiling(h * scale));
      if (size == ClientSize) return;
      ClientSize = size;
      if (Visible && anchorBottom.HasValue)
        Top = Math.Max(Screen.FromControl(this).WorkingArea.Top, anchorBottom.Value - Height);
    }

    // --- Drawing and the mouse

    protected override void OnPaint(PaintEventArgs e)
    {
      var g = e.Graphics;
      g.Clear(Theme.Bg);
      g.ScaleTransform(scale, scale);
      PopupPainter.Paint(g, model, hover, hits);
      g.ResetTransform();
      using (var pen = new Pen(Theme.Border)) g.DrawRectangle(pen, 0, 0, ClientSize.Width - 1, ClientSize.Height - 1);
    }

    Hit HitAt(Point p)
    {
      var q = new PointF(p.X / scale, p.Y / scale);
      return hits.LastOrDefault(x => x.Rect.Contains(q));
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
      base.OnMouseMove(e);
      var h = HitAt(e.Location);
      var id = h == null ? null : h.Id;
      Cursor = id == null ? Cursors.Default : Cursors.Hand;
      if (id != hover) { hover = id; Invalidate(); }
    }

    protected override void OnMouseLeave(EventArgs e)
    {
      base.OnMouseLeave(e);
      if (hover != null) { hover = null; Invalidate(); }
    }

    protected override void OnMouseUp(MouseEventArgs e)
    {
      base.OnMouseUp(e);
      if (e.Button != MouseButtons.Left) return;
      var h = HitAt(e.Location);
      if (h == null) return;
      Act(h.Id, h.Rect);
      RefreshModel();
    }

    void Act(string id, RectangleF at)
    {
      if (id == "enable") bridge.ToggleEnabled();
      else if (id.StartsWith("mode:"))
      {
        var m = (Mode)Enum.Parse(typeof(Mode), id.Substring(5));
        if (m != bridge.State.Mode) bridge.SetMode(m);
      }
      else if (id.StartsWith("station:"))
      {
        var s = id.Substring(8);
        if (s != bridge.State.Station) bridge.SetStation(s);
      }
      else if (id == "joysticks") HideThen(joysticks.ShowWindow);
      else if (id == "layout")
      {
        var all = bridge.Layouts.Load();
        ShowMenu(at, all.Layouts.Select(l => Item(
          l.Name + "  (" + l.Windows.Count + " window" + (l.Windows.Count == 1 ? "" : "s") + ")",
          l.Name == all.Current,
          () => { bridge.Layouts.Pick(l.Name); bridge.Log("Window layout: " + l.Name + "."); })));
      }
      else if (id == "snap") HideThen(bridge.SnapWindows);
      else if (id == "choose") HideThen(chooser.ShowChooser);
      else if (id == "new") HideThen(NewLayout);
      else if (id == "rename") HideThen(RenameLayout);
      else if (id == "delete") HideThen(DeleteLayout);
      else if (id == "openlayouts")
      {
        if (!System.IO.File.Exists(bridge.Layouts.Path)) bridge.Layouts.Save(bridge.Layouts.Load());
        Bridge.OpenFile(bridge.Layouts.Path);
      }
      else if (id == "reloadpads") bridge.ReloadControllers();
      else if (id == "settings")
        ShowMenu(at, new[]
        {
          Item("Open settings file", false, () => Bridge.OpenFile(bridge.Settings.Path)),
          Item("Reload settings", false, bridge.ReloadSettings),
          Item("Controller Priority", bridge.S.ControllerPriority, () => bridge.SetControllerPriority(!bridge.S.ControllerPriority)),
          Item("Virtual Xbox controller (real Driver Station)", bridge.S.VirtualXboxPad, () => bridge.SetVirtualXboxPad(!bridge.S.VirtualXboxPad)),
        });
      else if (id == "quit") Close();
    }

    // --- Dark drop-down menus

    static ToolStripMenuItem Item(string text, bool check, Action a)
    {
      var item = new ToolStripMenuItem(text) { Checked = check, ForeColor = Theme.Text, Padding = new Padding(2, 4, 10, 4) };
      item.Click += (s, e) => a();
      return item;
    }

    void ShowMenu(RectangleF at, IEnumerable<ToolStripMenuItem> items)
    {
      var menu = new ContextMenuStrip
      {
        Renderer = new DarkMenuRenderer(), ShowImageMargin = false, ShowCheckMargin = true,
        Font = new Font("Segoe UI", 10f), BackColor = Theme.Card,
      };
      menu.Items.AddRange(items.Cast<ToolStripItem>().ToArray());
      menu.MinimumSize = new Size((int)(at.Width * scale), 0);
      menuOpen = true;
      menu.Closed += (s, e) =>
      {
        menuOpen = false;
        BeginInvoke((Action)(() => { menu.Dispose(); RefreshModel(); if (ActiveForm != this) HidePopup(); }));
      };
      menu.Show(this, new Point((int)(at.X * scale), (int)(at.Bottom * scale) + 4));
    }

    class DarkMenuRenderer : ToolStripProfessionalRenderer
    {
      public DarkMenuRenderer() : base(new DarkColors()) { RoundedEdges = false; }

      protected override void OnRenderItemText(ToolStripItemTextRenderEventArgs e)
      {
        e.TextColor = Theme.Text;
        base.OnRenderItemText(e);
      }

      // A drawn blue check, instead of the light-theme check image.
      protected override void OnRenderItemCheck(ToolStripItemImageRenderEventArgs e)
      {
        var r = e.ImageRectangle;
        e.Graphics.SmoothingMode = System.Drawing.Drawing2D.SmoothingMode.AntiAlias;
        using (var pen = new Pen(Theme.Accent, 2f))
          e.Graphics.DrawLines(pen, new[]
          {
            new PointF(r.X + r.Width * 0.18f, r.Y + r.Height * 0.52f),
            new PointF(r.X + r.Width * 0.42f, r.Y + r.Height * 0.76f),
            new PointF(r.X + r.Width * 0.84f, r.Y + r.Height * 0.26f),
          });
      }
    }

    class DarkColors : ProfessionalColorTable
    {
      public override Color ToolStripDropDownBackground { get { return Theme.Card; } }
      public override Color MenuBorder { get { return Theme.Border; } }
      public override Color MenuItemBorder { get { return Theme.CardHover; } }
      public override Color MenuItemSelected { get { return Theme.CardHover; } }
      public override Color MenuItemSelectedGradientBegin { get { return Theme.CardHover; } }
      public override Color MenuItemSelectedGradientEnd { get { return Theme.CardHover; } }
      public override Color ImageMarginGradientBegin { get { return Theme.Card; } }
      public override Color ImageMarginGradientMiddle { get { return Theme.Card; } }
      public override Color ImageMarginGradientEnd { get { return Theme.Card; } }
      public override Color CheckBackground { get { return Theme.Card; } }
      public override Color CheckSelectedBackground { get { return Theme.CardHover; } }
      public override Color CheckPressedBackground { get { return Theme.CardHover; } }
      public override Color SeparatorDark { get { return Theme.Border; } }
      public override Color SeparatorLight { get { return Theme.Border; } }
    }

    // --- Status

    IconState CurrentIconState()
    {
      return !bridge.Sim.Connected ? IconState.NoSim : bridge.RobotEnabled ? IconState.Enabled : IconState.Disabled;
    }

    void UpdateIcon()
    {
      var s = CurrentIconState();
      if (shownIcon == s) return;
      shownIcon = s;
      Icon = icons[s];
      var old = tray.Icon;
      tray.Icon = new Icon(icons[s], SystemInformation.SmallIconSize);
      if (old != null) old.Dispose();
      // The tray icon's tooltip (63 characters at most).
      tray.Text = Bridge.AppName + (s == IconState.NoSim ? " (no simulator)" : s == IconState.Enabled ? " (enabled)" : " (disabled)");
      if (Visible) RefreshModel();
    }

    void RefreshModel()
    {
      var b = bridge;
      var m = new PopupModel
      {
        Connected = b.Sim.Connected, Enabled = b.RobotEnabled, EnableKey = b.S.ToggleEnableKey ?? "",
        Mode = b.State.Mode, Station = b.State.Station, Last = b.LastMessage,
      };
      // One line per joystick, then controllers that aren't in one, with batteries.
      var ids = b.ControllerIds();
      var shown = b.Joysticks.Resolve(ids);
      var summary = new List<string>();
      for (int slot = 0; slot < shown.Length; slot++)
      {
        var id = shown[slot];
        var name = "Joystick " + slot;
        if (id.Length == 0) { m.Devices.Add(new DeviceRow(name, "empty", dim: true)); summary.Add("empty"); continue; }
        bool on = b.Joysticks.IsEnabled(id);
        summary.Add(Bridge.InputName(id) + (on ? "" : " (off)"));
        string value = Bridge.InputName(id);
        if (!on) value += " (disabled)";
        else if (id == JoystickAssignment.KeyboardId && b.TypingElsewhere && b.KeyboardAppInFront()) value += " (paused: menu open)";
        var pad = b.PadFor(id);
        int level = pad == null ? -1 : pad.PowerLevel();
        m.Devices.Add(new DeviceRow(name, value, Battery.Label(level), dim: !on, warn: Battery.IsLow(level)));
      }
      foreach (var id in b.Joysticks.Unassigned(ids).Where(x => x != JoystickAssignment.KeyboardId))
      {
        var pad = b.PadFor(id);
        int level = pad == null ? -1 : pad.PowerLevel();
        m.Devices.Add(new DeviceRow("Not used", id, Battery.Label(level), dim: true, warn: Battery.IsLow(level)));
      }
      if (b.Pads.Connected.Count == 0) m.Devices.Add(new DeviceRow("Controllers", "none connected", dim: true));
      m.JoysticksSummary = string.Join(", ", summary);
      if (b.Settings.Error.Length > 0) m.Warnings.Add(b.Settings.Error);
      if (b.Pads.Error.Length > 0) m.Warnings.Add(b.Pads.Error);

      var all = b.Layouts.Load();
      var w = all.CurrentLayout.Windows;
      m.LayoutName = all.Current;
      m.LayoutCount = all.Layouts.Count;
      m.LayoutInfo = w.Count == 0 ? "No windows chosen yet."
        : w.Count + " window" + (w.Count == 1 ? "" : "s") + " (" + string.Join(", ", w.Select(x => x.App).Distinct().OrderBy(x => x)) + ")";
      model = m;
      if (!IsHandleCreated) return;
      FitSize();
      Invalidate();
    }

    // --- Layout actions

    void NewLayout()
    {
      var name = NamePrompt.Ask("New layout", "Name the new window layout.", bridge.Layouts.NextDefaultName());
      if (name == null) return;
      var problem = bridge.Layouts.NameProblem(name);
      if (problem != null) { bridge.Log(problem); return; }
      bridge.Layouts.Add(name);
      bridge.Log("Made layout \"" + name.Trim() + "\".");
      chooser.ShowChooser();
    }

    void RenameLayout()
    {
      var old = bridge.Layouts.Load().Current;
      var name = NamePrompt.Ask("Rename layout", "New name for \"" + old + "\":", old);
      if (name == null || name.Trim() == old) return;
      var problem = bridge.Layouts.NameProblem(name, allowing: old);
      if (problem != null) { bridge.Log(problem); return; }
      bridge.Layouts.RenameCurrent(name);
      bridge.Log("Renamed \"" + old + "\" to \"" + name.Trim() + "\".");
    }

    void DeleteLayout()
    {
      var all = bridge.Layouts.Load();
      if (all.Layouts.Count <= 1) return;
      if (!NamePrompt.Confirm("Delete \"" + all.Current + "\"?", "Its saved window positions are removed.", "Delete")) return;
      var gone = all.Current;
      bridge.Layouts.DeleteCurrent();
      bridge.Log("Deleted \"" + gone + "\"; now using \"" + bridge.Layouts.Load().Current + "\".");
    }
  }
}
