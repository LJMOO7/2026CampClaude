// Draws the pop-up: a dark panel with the robot's status, Driver Station
// controls, inputs and window layouts. Pure System.Drawing, so a preview can
// be rendered on any OS (see tests/Preview.cs).

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Linq;

namespace SimControllerBridge
{
  // Everything the pop-up shows.
  class PopupModel
  {
    public bool Connected;
    public bool Enabled;
    public string EnableKey = "return";
    public Mode Mode = Mode.Teleop;
    public string Station = "red1";
    public string JoysticksSummary = "";     // e.g. "Xbox Controller, Keyboard"
    public List<DeviceRow> Devices = new List<DeviceRow>();
    public string Last = "";
    public List<string> Warnings = new List<string>();
    public string LayoutName = "Layout 1";
    public string LayoutInfo = "";
    public int LayoutCount = 1;
  }

  // A status line: "Joystick 0", "Xbox Controller", and on the right "battery: low".
  class DeviceRow
  {
    public string Name, Value, Detail;
    public bool Dim;      // empty, disabled or not sending
    public bool Warn;     // a low battery

    public DeviceRow(string name, string value, string detail = "", bool dim = false, bool warn = false)
    { Name = name; Value = value; Detail = detail ?? ""; Dim = dim; Warn = warn; }
  }

  class Hit
  {
    public RectangleF Rect;
    public string Id;
  }

  static class Theme
  {
    public static readonly Color Bg = Hex("141a24");
    public static readonly Color Card = Hex("1d2532");
    public static readonly Color CardHover = Hex("263042");
    public static readonly Color Border = Hex("2b3547");
    public static readonly Color Text = Hex("e8ecf3");
    public static readonly Color Muted = Hex("8e9ab0");
    public static readonly Color Faint = Hex("5f6b80");
    public static readonly Color Accent = Hex("4f86ff");
    public static readonly Color AccentHover = Hex("6b9aff");
    public static readonly Color Green = Hex("34c779");
    public static readonly Color GreenBg = Hex("173527");
    public static readonly Color Amber = Hex("f2b84b");
    public static readonly Color Red = Hex("ff6b61");
    public static readonly Color AllianceRed = Hex("e5484d");
    public static readonly Color AllianceBlue = Hex("3b82f6");

    public static Color Hex(string h)
    {
      return Color.FromArgb(Convert.ToInt32(h.Substring(0, 2), 16), Convert.ToInt32(h.Substring(2, 2), 16), Convert.ToInt32(h.Substring(4, 2), 16));
    }

    public static Color Mix(Color a, Color b, float t)
    {
      return Color.FromArgb((int)(a.R + (b.R - a.R) * t), (int)(a.G + (b.G - a.G) * t), (int)(a.B + (b.B - a.B) * t));
    }
  }

  static class PopupPainter
  {
    public const float Width = 360;
    const float Pad = 16;
    const float Inner = Width - 2 * Pad;

    static string fontFamily;
    static string Family()
    {
      if (fontFamily != null) return fontFamily;
      var installed = new InstalledFontCollection().Families.Select(f => f.Name).ToList();
      fontFamily = new[] { "Segoe UI Variable Text", "Segoe UI", "Helvetica Neue", "Arial" }.FirstOrDefault(installed.Contains) ?? FontFamily.GenericSansSerif.Name;
      return fontFamily;
    }

    static Font F(float px, FontStyle style = FontStyle.Regular) { return new Font(Family(), px, style, GraphicsUnit.Pixel); }

    static GraphicsPath Round(RectangleF r, float radius)
    {
      var p = new GraphicsPath();
      float d = radius * 2;
      p.AddArc(r.X, r.Y, d, d, 180, 90);
      p.AddArc(r.Right - d, r.Y, d, d, 270, 90);
      p.AddArc(r.Right - d, r.Bottom - d, d, d, 0, 90);
      p.AddArc(r.X, r.Bottom - d, d, d, 90, 90);
      p.CloseFigure();
      return p;
    }

    static void FillRound(Graphics g, RectangleF r, float radius, Color fill, Color? border = null)
    {
      using (var path = Round(r, radius))
      {
        using (var b = new SolidBrush(fill)) g.FillPath(b, path);
        if (border.HasValue) using (var pen = new Pen(border.Value, 1)) g.DrawPath(pen, path);
      }
    }

    static void Text(Graphics g, string s, Font f, Color c, float x, float y, float w = 0, StringAlignment align = StringAlignment.Near)
    {
      using (var b = new SolidBrush(c))
      using (var fmt = new StringFormat { Alignment = align, Trimming = StringTrimming.EllipsisCharacter, FormatFlags = StringFormatFlags.NoWrap })
      {
        if (w > 0) g.DrawString(s, f, b, new RectangleF(x, y, w, f.GetHeight(g) + 4), fmt);
        else g.DrawString(s, f, b, x, y, fmt);
      }
    }

    // Wrapped text; returns its height.
    static float Wrapped(Graphics g, string s, Font f, Color c, float x, float y, float w, bool draw = true)
    {
      var size = g.MeasureString(s, f, (int)w);
      if (draw) using (var b = new SolidBrush(c)) g.DrawString(s, f, b, new RectangleF(x, y, w, size.Height + 2));
      return size.Height;
    }

    static string Short(Mode m) { return m == Mode.Autonomous ? "Auto" : m.ToString(); }

    // Draws the whole pop-up and returns its height. "hover" is the Id under
    // the mouse; "hits" gets every clickable area.
    public static float Paint(Graphics g, PopupModel m, string hover, List<Hit> hits)
    {
      g.SmoothingMode = SmoothingMode.AntiAlias;
      g.TextRenderingHint = TextRenderingHint.AntiAliasGridFit;
      hits.Clear();
      Func<string, bool> hot = id => hover == id;
      Action<RectangleF, string> hit = (r, id) => hits.Add(new Hit { Rect = r, Id = id });

      using (var title = F(15, FontStyle.Bold))
      using (var body = F(13))
      using (var bodyBold = F(13, FontStyle.Bold))
      using (var small = F(11.5f))
      using (var smallBold = F(11.5f, FontStyle.Bold))
      using (var label = F(11, FontStyle.Bold))
      using (var big = F(17, FontStyle.Bold))
      {
        float y = Pad;

        // --- Header: icon, name, status pill
        using (var icon = Icons.Draw(!m.Connected ? IconState.NoSim : m.Enabled ? IconState.Enabled : IconState.Disabled, 64))
          g.DrawImage(icon, Pad, y, 30, 30);
        Text(g, "Sim Controller Bridge", title, Theme.Text, Pad + 40, y + 6);
        string pill = !m.Connected ? "No simulator" : m.Enabled ? "Enabled" : "Disabled";
        Color pillColor = !m.Connected ? Theme.Red : m.Enabled ? Theme.Green : Theme.Muted;
        float pw = g.MeasureString(pill, smallBold).Width + 22;
        var pr = new RectangleF(Width - Pad - pw, y + 5, pw, 21);
        FillRound(g, pr, 10.5f, Theme.Mix(Theme.Bg, pillColor, 0.18f));
        using (var dot = new SolidBrush(pillColor)) g.FillEllipse(dot, pr.X + 8, pr.Y + 7.5f, 6, 6);
        Text(g, pill, smallBold, pillColor, pr.X + 17, pr.Y + 3);
        y += 44;

        // --- Enable card
        var er = new RectangleF(Pad, y, Inner, 62);
        Color ebg = m.Enabled ? Theme.GreenBg : Theme.Card;
        if (hot("enable")) ebg = Theme.Mix(ebg, Color.White, 0.05f);
        FillRound(g, er, 12, ebg, m.Enabled ? Theme.Mix(Theme.GreenBg, Theme.Green, 0.35f) : Theme.Border);
        Text(g, m.Enabled ? "Robot enabled" : "Robot disabled", big, Theme.Text, er.X + 16, er.Y + 11);
        string sub = !m.Connected ? "Waiting for the simulator to start" :
          (string.IsNullOrEmpty(m.EnableKey) ? "Click to " + (m.Enabled ? "disable" : "enable") :
           "Press " + char.ToUpper(m.EnableKey[0]) + m.EnableKey.Substring(1) + " in the sim to toggle");
        Text(g, sub, small, Theme.Muted, er.X + 16, er.Y + 35, Inner - 90);
        // Switch
        var sw = new RectangleF(er.Right - 16 - 46, er.Y + 19, 46, 24);
        FillRound(g, sw, 12, m.Enabled ? Theme.Green : Theme.Faint);
        using (var knob = new SolidBrush(Color.White))
          g.FillEllipse(knob, m.Enabled ? sw.Right - 21 : sw.X + 3, sw.Y + 3, 18, 18);
        hit(er, "enable");
        y += 62 + 18;

        // --- Mode
        Text(g, "Mode", label, Theme.Muted, Pad, y);
        y += 18;
        var modes = new[] { Mode.Teleop, Mode.Autonomous, Mode.Test };
        var seg = new RectangleF(Pad, y, Inner, 34);
        FillRound(g, seg, 9, Theme.Card, Theme.Border);
        float sw3 = (Inner - 6) / 3;
        for (int i = 0; i < 3; i++)
        {
          var r = new RectangleF(Pad + 3 + i * sw3, y + 3, sw3, 28);
          bool on = m.Mode == modes[i];
          if (on) FillRound(g, r, 7, Theme.Accent);
          else if (hot("mode:" + modes[i])) FillRound(g, r, 7, Theme.CardHover);
          Text(g, Short(modes[i]), on ? bodyBold : body, on ? Color.White : Theme.Text, r.X, r.Y + 6, r.Width, StringAlignment.Center);
          hit(r, "mode:" + modes[i]);
        }
        y += 34 + 14;

        // --- Alliance station
        Text(g, "Alliance station", label, Theme.Muted, Pad, y);
        y += 18;
        float gap = 6, cw = (Inner - gap * 5 - 8) / 6;
        float x = Pad;
        for (int i = 0; i < 6; i++)
        {
          if (i == 3) x += 8;
          var st = DriverStation.Stations[i];
          var r = new RectangleF(x, y, cw, 32);
          Color team = st.StartsWith("red") ? Theme.AllianceRed : Theme.AllianceBlue;
          bool on = m.Station == st;
          Color fill = on ? team : hot("station:" + st) ? Theme.Mix(Theme.Card, team, 0.28f) : Theme.Mix(Theme.Card, team, 0.12f);
          FillRound(g, r, 8, fill, on ? (Color?)null : Theme.Mix(Theme.Border, team, 0.35f));
          Text(g, (st.StartsWith("red") ? "R" : "B") + st.Substring(st.Length - 1), on ? bodyBold : body,
               on ? Color.White : Theme.Mix(Theme.Text, team, 0.35f), r.X, r.Y + 7, r.Width, StringAlignment.Center);
          hit(r, "station:" + st);
          x += cw + gap;
        }
        y += 32 + 14;

        // --- Joysticks (opens the Joysticks window)
        Text(g, "Joysticks", label, Theme.Muted, Pad, y);
        y += 18;
        var dr = new RectangleF(Pad, y, Inner, 34);
        FillRound(g, dr, 9, hot("joysticks") ? Theme.CardHover : Theme.Card, Theme.Border);
        float ew = g.MeasureString("Joysticks…", small).Width;
        Text(g, m.JoysticksSummary, body, Theme.Text, dr.X + 12, dr.Y + 8, Inner - ew - 36);
        Text(g, "Joysticks…", small, hot("joysticks") ? Theme.AccentHover : Theme.Accent, dr.Right - ew - 12, dr.Y + 9);
        hit(dr, "joysticks");
        y += 34 + 18;

        // --- Inputs card
        float rows = Math.Max(1, m.Devices.Count) + 1;
        var ir = new RectangleF(Pad, y, Inner, 14 + rows * 22 + 6);
        FillRound(g, ir, 12, Theme.Card, Theme.Border);
        float iy = ir.Y + 10;
        Row(g, small, m.Connected ? Theme.Green : Theme.Red, "Simulator", m.Connected ? "connected" : "waiting for it to start", ir.X + 14, iy, Inner - 28);
        iy += 22;
        if (m.Devices.Count == 0) Row(g, small, Theme.Faint, "Inputs", "none", ir.X + 14, iy, Inner - 28);
        foreach (var d in m.Devices)
        {
          float dw = d.Detail.Length == 0 ? 0 : g.MeasureString(d.Detail, small).Width + 6;
          Row(g, small, d.Dim ? Theme.Faint : Theme.Accent, d.Name, d.Value, ir.X + 14, iy, Inner - 28 - dw);
          if (dw > 0) Text(g, d.Detail, small, d.Warn ? Theme.Amber : Theme.Muted, ir.Right - 14 - dw, iy, dw, StringAlignment.Far);
          iy += 22;
        }
        y = ir.Bottom + 18;

        // --- Window layout card
        Text(g, "Window layout", label, Theme.Muted, Pad, y);
        y += 18;
        var lc = new RectangleF(Pad, y, Inner, 128);
        FillRound(g, lc, 12, Theme.Card, Theme.Border);
        var lr = new RectangleF(lc.X + 10, lc.Y + 10, Inner - 20, 40);
        if (hot("layout")) FillRound(g, lr, 8, Theme.CardHover);
        Text(g, m.LayoutName, bodyBold, Theme.Text, lr.X + 6, lr.Y + 3, lr.Width - 30);
        Text(g, m.LayoutInfo, small, Theme.Muted, lr.X + 6, lr.Y + 21, lr.Width - 30);
        Chevron(g, lr.Right - 14, lr.Y + 18);
        hit(lr, "layout");
        float by = lr.Bottom + 8;
        float bw = (Inner - 20 - 8) / 2;
        Button(g, new RectangleF(lc.X + 10, by, bw, 34), "Snap windows", bodyBold, true, hot("snap"));
        hit(new RectangleF(lc.X + 10, by, bw, 34), "snap");
        Button(g, new RectangleF(lc.X + 18 + bw, by, bw, 34), "Choose windows…", body, false, hot("choose"));
        hit(new RectangleF(lc.X + 18 + bw, by, bw, 34), "choose");
        by += 34 + 8;
        // Small text links: New · Rename · Delete · Open file
        float lx = lc.X + 16;
        foreach (var link in new[] { "new:New", "rename:Rename", "delete:Delete", "openlayouts:Open file" })
        {
          var parts = link.Split(':');
          bool disabled = parts[0] == "delete" && m.LayoutCount <= 1;
          float w = g.MeasureString(parts[1], small).Width;
          var r = new RectangleF(lx - 4, by - 2, w + 8, 20);
          Text(g, parts[1], small, disabled ? Theme.Faint : hot(parts[0]) ? Theme.AccentHover : Theme.Accent, lx, by);
          if (!disabled) hit(r, parts[0]);
          lx += w + 18;
        }
        y = lc.Bottom + 14;

        // --- Messages
        foreach (var w in m.Warnings)
        {
          // Warning triangle, drawn (GDI+ has no fallback font for symbols).
          using (var b = new SolidBrush(Theme.Amber))
            g.FillPolygon(b, new[] { new PointF(Pad + 6, y + 2), new PointF(Pad + 12, y + 13), new PointF(Pad, y + 13) });
          using (var b = new SolidBrush(Theme.Bg)) g.FillRectangle(b, Pad + 5.3f, y + 5.5f, 1.4f, 4.5f);
          float h = Wrapped(g, w, small, Theme.Amber, Pad + 18, y, Inner - 18);
          y += h + 6;
        }
        if (m.Last.Length > 0)
        {
          float h = Wrapped(g, m.Last, small, Theme.Muted, Pad, y, Inner);
          y += h + 8;
        }

        // --- Footer
        using (var pen = new Pen(Theme.Border)) g.DrawLine(pen, 0, y, Width, y);
        y += 10;
        float fx = Pad;
        foreach (var f in new[] { "reloadpads:Reload controllers", "settings:Settings" })
        {
          var parts = f.Split(':');
          bool menu = parts[0] == "settings";
          float w = g.MeasureString(parts[1], small).Width + 20 + (menu ? 14 : 0);
          var r = new RectangleF(fx, y, w, 28);
          if (hot(parts[0])) FillRound(g, r, 7, Theme.CardHover);
          Text(g, parts[1], small, Theme.Text, r.X + 10, r.Y + 6);
          if (menu) Chevron(g, r.Right - 14, r.Y + 14);
          hit(r, parts[0]);
          fx += w + 4;
        }
        float qw = g.MeasureString("Quit", smallBold).Width + 20;
        var qr = new RectangleF(Width - Pad - qw, y, qw, 28);
        if (hot("quit")) FillRound(g, qr, 7, Theme.Mix(Theme.Bg, Theme.Red, 0.2f));
        Text(g, "Quit", smallBold, Theme.Red, qr.X + 10, qr.Y + 6);
        hit(qr, "quit");
        y += 28 + 10;
        return y;
      }
    }

    static void Row(Graphics g, Font f, Color dot, string name, string value, float x, float y, float w)
    {
      using (var b = new SolidBrush(dot)) g.FillEllipse(b, x, y + 5, 7, 7);
      Text(g, name, f, Theme.Muted, x + 15, y, 95);
      Text(g, value, f, Theme.Text, x + 110, y, w - 110);
    }

    static void Button(Graphics g, RectangleF r, string text, Font f, bool primary, bool hover)
    {
      Color fill = primary ? (hover ? Theme.AccentHover : Theme.Accent) : (hover ? Theme.CardHover : Theme.Mix(Theme.Card, Color.White, 0.04f));
      FillRound(g, r, 8, fill, primary ? (Color?)null : Theme.Border);
      Text(g, text, f, primary ? Color.White : Theme.Text, r.X, r.Y + (r.Height - f.GetHeight(g)) / 2 - 1, r.Width, StringAlignment.Center);
    }

    static void Chevron(Graphics g, float x, float y)
    {
      using (var pen = new Pen(Theme.Muted, 1.8f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
        g.DrawLines(pen, new[] { new PointF(x - 4, y - 2), new PointF(x, y + 2), new PointF(x + 4, y - 2) });
    }
  }
}
