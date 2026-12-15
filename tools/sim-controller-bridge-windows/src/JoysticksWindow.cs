// "Joysticks...": a small window with a drop zone for joystick 0 (driver) and
// joystick 1 (operator), plus Unassigned. Each input (the keyboard and every
// connected controller) is a row: drag it onto a zone (dropping on a used one
// swaps them), and uncheck it to disable it, so its joystick sends nothing.
// The rows follow controllers connecting and disconnecting.

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;

namespace SimControllerBridge
{
  class JoysticksWindow
  {
    const string DragFormat = "SimControllerBridge.Input";
    readonly Bridge bridge;
    Form form;
    FlowLayoutPanel body;
    Timer refresh;
    ToolTip tips;
    string shownSignature;
    bool dragging;
    float k = 1;     // pixels per 96-dpi pixel

    public JoysticksWindow(Bridge bridge) { this.bridge = bridge; }

    int Px(float v) { return (int)Math.Round(v * k); }

    public void ShowWindow()
    {
      if (form != null && !form.IsDisposed) { form.Activate(); return; }
      form = Dark.Dialog("Joysticks");
      // Sizes here are scaled by hand (Px), since rows are rebuilt while it's open.
      form.AutoScaleMode = AutoScaleMode.None;
      using (var g = form.CreateGraphics()) k = Math.Max(1f, g.DpiX / 96f);
      form.Padding = new Padding(Px(18), Px(14), Px(18), Px(16));

      var stack = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true, BackColor = Theme.Bg };
      stack.Controls.Add(Dark.Title("Joysticks"));
      stack.Controls.Add(Dark.Note("Drag an input onto a joystick; dropping it on a used one swaps them. Uncheck an input to disable it: its joystick sends nothing.", Px(ZoneWidth)));
      body = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true, BackColor = Theme.Bg, Margin = new Padding(0) };
      stack.Controls.Add(body);
      form.Controls.Add(stack);

      refresh = new Timer { Interval = 300 };
      refresh.Tick += (s, e) => Rebuild(force: false);
      tips = new ToolTip();
      form.FormClosed += (s, e) => { refresh.Stop(); refresh.Dispose(); tips.Dispose(); form = null; };
      Rebuild(force: true);
      refresh.Start();
      form.Show();
      form.Activate();
    }

    const float ZoneWidth = 380;

    // One input as shown in a zone.
    class Row
    {
      public string Id, Name, Battery;
      public bool Enabled, Low;
    }

    List<Row>[] Zones(out string[] placeholders)
    {
      var b = bridge;
      var ids = b.ControllerIds();
      var a = b.Joysticks;
      var shown = a.Resolve(ids);
      Func<string, Row> row = id =>
      {
        var pad = b.PadFor(id);
        int level = pad == null ? -1 : pad.PowerLevel();
        return new Row { Id = id, Name = Bridge.InputName(id), Battery = Battery.Label(level), Enabled = a.IsEnabled(id), Low = Battery.IsLow(level) };
      };
      var zones = new List<Row>[JoystickAssignment.SlotCount + 1];
      placeholders = new string[zones.Length];
      for (int i = 0; i < JoystickAssignment.SlotCount; i++)
      {
        zones[i] = shown[i].Length > 0 ? new List<Row> { row(shown[i]) } : new List<Row>();
        var saved = a.Saved[i];
        placeholders[i] = saved.Length > 0 && saved != JoystickAssignment.AnyController && saved != JoystickAssignment.KeyboardId
          ? saved + " isn't connected. Drag an input here."
          : saved == JoystickAssignment.AnyController ? "No controller connected. Drag an input here."
          : "Empty. Drag an input here.";
      }
      zones[zones.Length - 1] = a.Unassigned(ids).Select(row).ToList();
      placeholders[zones.Length - 1] = "Nothing here.";
      return zones;
    }

    // Rebuilds after the current event, since it disposes the control that raised it.
    void RebuildSoon()
    {
      var f = form;
      if (f != null && !f.IsDisposed) f.BeginInvoke((Action)(() => Rebuild(force: true)));
    }

    // Rebuilds the zones when something changed (never during a drag, which
    // would pull the row out from under the mouse).
    void Rebuild(bool force)
    {
      if (form == null || dragging) return;
      string[] placeholders;
      var zones = Zones(out placeholders);
      var sig = string.Join("\n", zones.Select(z => string.Join("|", z.Select(r => r.Id + "/" + r.Enabled + "/" + r.Battery))))
        + "\n" + string.Join("|", placeholders);
      if (!force && sig == shownSignature) return;
      shownSignature = sig;

      body.SuspendLayout();
      var old = body.Controls.Cast<Control>().ToList();
      body.Controls.Clear();
      foreach (var c in old) c.Dispose();
      for (int z = 0; z < zones.Length; z++)
      {
        int slot = z < JoystickAssignment.SlotCount ? z : -1;
        string title = slot >= 0 ? JoystickAssignment.SlotNames[slot] : "Unassigned";
        body.Controls.Add(new Label
        {
          Text = title, AutoSize = true, ForeColor = Theme.Muted, Font = new Font("Segoe UI Semibold", 9f),
          Margin = new Padding(0, Px(z == 0 ? 2 : 10), 0, Px(4)),
        });
        body.Controls.Add(Zone(slot, zones[z], placeholders[z]));
      }
      body.ResumeLayout();
    }

    Control Zone(int slot, List<Row> rows, string placeholder)
    {
      var zone = new FlowLayoutPanel
      {
        FlowDirection = FlowDirection.TopDown, WrapContents = false, BackColor = Theme.Card, AllowDrop = true,
        Width = Px(ZoneWidth), Height = Px(Math.Max(1, rows.Count) * 38 + 10), Padding = new Padding(Px(5)), Margin = new Padding(0),
        BorderStyle = BorderStyle.FixedSingle,
      };
      if (rows.Count == 0)
        zone.Controls.Add(new Label
        {
          Text = placeholder, AutoSize = false, Width = Px(ZoneWidth - 16), Height = Px(34), TextAlign = ContentAlignment.MiddleLeft,
          ForeColor = Theme.Faint, Padding = new Padding(Px(6), 0, 0, 0), Margin = new Padding(0),
        });
      foreach (var r in rows) zone.Controls.Add(RowControl(r));
      Accept(zone, zone, slot);
      return zone;
    }

    Control RowControl(Row r)
    {
      var panel = new Panel
      {
        Width = Px(ZoneWidth - 16), Height = Px(34), Margin = new Padding(0, 0, 0, Px(4)),
        BackColor = Theme.Mix(Theme.Card, Color.White, 0.05f), Cursor = Cursors.SizeAll,
      };
      var box = new CheckBox
      {
        Checked = r.Enabled, AutoSize = true, Location = new Point(Px(8), Px(9)), FlatStyle = FlatStyle.Flat,
        BackColor = panel.BackColor, Cursor = Cursors.Hand,
      };
      box.FlatAppearance.BorderColor = Theme.Muted;
      box.FlatAppearance.CheckedBackColor = Theme.Accent;
      box.CheckedChanged += (s, e) => { bridge.SetInputEnabled(r.Id, box.Checked); RebuildSoon(); };
      tips.SetToolTip(box, "Unchecked: disabled, sends nothing");
      var name = new Label
      {
        Text = r.Name + (r.Enabled ? "" : "  (disabled)"), AutoSize = false, AutoEllipsis = true,
        Location = new Point(Px(30), 0), Size = new Size(Px(ZoneWidth - 16 - 30 - 120), Px(34)), TextAlign = ContentAlignment.MiddleLeft,
        ForeColor = r.Enabled ? Theme.Text : Theme.Faint, BackColor = panel.BackColor, Cursor = Cursors.SizeAll,
      };
      var battery = new Label
      {
        Text = r.Battery, AutoSize = false, Location = new Point(Px(ZoneWidth - 16 - 120), 0), Size = new Size(Px(112), Px(34)),
        TextAlign = ContentAlignment.MiddleRight, ForeColor = r.Low ? Theme.Amber : Theme.Muted, BackColor = panel.BackColor, Cursor = Cursors.SizeAll,
      };
      panel.Controls.Add(box);
      panel.Controls.Add(name);
      panel.Controls.Add(battery);
      foreach (var c in new Control[] { panel, name, battery }) Draggable(c, r.Id);
      return panel;
    }

    // Starts a drag once the mouse moves past the system drag distance, so a
    // plain click (e.g. on the checkbox) still works.
    void Draggable(Control c, string id)
    {
      Rectangle start = Rectangle.Empty;
      c.MouseDown += (s, e) =>
      {
        if (e.Button != MouseButtons.Left) return;
        var d = SystemInformation.DragSize;
        start = new Rectangle(new Point(e.X - d.Width / 2, e.Y - d.Height / 2), d);
      };
      c.MouseUp += (s, e) => start = Rectangle.Empty;
      c.MouseMove += (s, e) =>
      {
        if (e.Button != MouseButtons.Left || start == Rectangle.Empty || start.Contains(e.Location)) return;
        start = Rectangle.Empty;
        dragging = true;
        try { c.DoDragDrop(new DataObject(DragFormat, id), DragDropEffects.Move); }
        finally { dragging = false; }
        RebuildSoon();
      };
    }

    // Makes a zone and everything in it accept dropped inputs for that slot.
    void Accept(Control c, Control zone, int slot)
    {
      c.AllowDrop = true;
      c.DragEnter += (s, e) =>
      {
        bool ours = e.Data.GetDataPresent(DragFormat);
        e.Effect = ours ? DragDropEffects.Move : DragDropEffects.None;
        if (ours) zone.BackColor = Theme.CardHover;
      };
      c.DragOver += (s, e) => e.Effect = e.Data.GetDataPresent(DragFormat) ? DragDropEffects.Move : DragDropEffects.None;
      c.DragLeave += (s, e) => zone.BackColor = Theme.Card;
      c.DragDrop += (s, e) =>
      {
        zone.BackColor = Theme.Card;
        var id = e.Data.GetData(DragFormat) as string;
        // The rows are rebuilt once the drag ends.
        if (id != null) bridge.DropInput(id, slot);
      };
      foreach (Control child in c.Controls) Accept(child, zone, slot);
    }
  }
}
