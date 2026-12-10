// Dialogs: Choose Windows, the layout name prompt and the delete confirmation,
// in the pop-up's dark style.

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Runtime.InteropServices;
using System.Windows.Forms;

namespace SimControllerBridge
{
  // Shared dark styling for the dialogs.
  static class Dark
  {
    [DllImport("dwmapi.dll")] static extern int DwmSetWindowAttribute(IntPtr hwnd, int attr, ref int value, int size);

    public static Form Dialog(string title)
    {
      var f = new Form
      {
        Text = title, FormBorderStyle = FormBorderStyle.FixedDialog, MaximizeBox = false, MinimizeBox = false,
        StartPosition = FormStartPosition.CenterScreen, TopMost = true, ShowInTaskbar = true, AutoSize = true,
        AutoSizeMode = AutoSizeMode.GrowAndShrink, AutoScaleMode = AutoScaleMode.Dpi, AutoScaleDimensions = new SizeF(96f, 96f),
        Font = new Font("Segoe UI", 9.75f), Padding = new Padding(22, 18, 22, 18), Icon = Icons.Make(IconState.Enabled),
        BackColor = Theme.Bg, ForeColor = Theme.Text,
      };
      // A dark title bar (Windows 10 20H1+ and 11) and rounded corners (11).
      f.HandleCreated += (s, e) =>
      {
        int on = 1, round = 2;
        try { DwmSetWindowAttribute(f.Handle, 20, ref on, 4); DwmSetWindowAttribute(f.Handle, 33, ref round, 4); } catch (Exception) { }
      };
      return f;
    }

    public static Label Title(string text)
    {
      return new Label { Text = text, AutoSize = true, Font = new Font("Segoe UI Semibold", 12.5f), ForeColor = Theme.Text, Margin = new Padding(0, 0, 0, 4) };
    }

    public static Label Note(string text, int width)
    {
      return new Label { Text = text, AutoSize = true, MaximumSize = new Size(width, 0), ForeColor = Theme.Muted, Margin = new Padding(0, 2, 0, 12) };
    }

    public static Button Button(string text, bool primary = false, bool danger = false)
    {
      var fill = danger ? Theme.Red : primary ? Theme.Accent : Theme.Card;
      var b = new Button
      {
        Text = text, AutoSize = true, FlatStyle = FlatStyle.Flat, BackColor = fill, ForeColor = primary || danger ? Color.White : Theme.Text,
        Padding = new Padding(10, 3, 10, 3), Margin = new Padding(8, 0, 0, 0), Cursor = Cursors.Hand,
        Font = primary || danger ? new Font("Segoe UI Semibold", 9.75f) : new Font("Segoe UI", 9.75f), UseVisualStyleBackColor = false,
      };
      b.FlatAppearance.BorderColor = primary || danger ? fill : Theme.Border;
      b.FlatAppearance.MouseOverBackColor = danger ? Theme.Mix(fill, Color.White, 0.12f) : primary ? Theme.AccentHover : Theme.CardHover;
      b.FlatAppearance.MouseDownBackColor = Theme.Mix(fill, Color.Black, 0.15f);
      return b;
    }

    // A row of buttons pushed to the right edge, with optional ones on the left.
    public static Control ButtonRow(int width, Button[] left, Button[] right)
    {
      var t = new TableLayoutPanel { ColumnCount = left.Length + 1 + right.Length, AutoSize = true, Width = width, Margin = new Padding(0, 14, 0, 0), BackColor = Theme.Bg };
      for (int i = 0; i < left.Length; i++) t.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
      t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
      for (int i = 0; i < right.Length; i++) t.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
      for (int i = 0; i < left.Length; i++) { left[i].Margin = new Padding(0, 0, 8, 0); t.Controls.Add(left[i], i, 0); }
      for (int i = 0; i < right.Length; i++) t.Controls.Add(right[i], left.Length + 1 + i, 0);
      return t;
    }
  }

  // "Choose Windows...": every open window with a checkbox (plus saved windows
  // that aren't open now). Save Selected saves the checked ones, in the order
  // they were checked, at their current position and size.
  class WindowChooser
  {
    readonly Bridge bridge;
    Form form;

    public WindowChooser(Bridge bridge) { this.bridge = bridge; }

    public void ShowChooser()
    {
      if (form != null && !form.IsDisposed) form.Close();
      var layout = bridge.Layouts.CurrentWindows();
      var rows = new List<SavedWindow>();
      var open = new List<bool>();
      foreach (var w in WindowOps.OpenWindows().OrderBy(w => w.App, StringComparer.OrdinalIgnoreCase))
      {
        rows.Add(WindowOps.ToSaved(w));
        open.Add(true);
      }
      var openKeys = new HashSet<string>(rows.Select(r => r.Key));
      foreach (var w in layout.Where(w => !openKeys.Contains(w.Key))) { rows.Add(w); open.Add(false); }
      var order = new ChooserOrder(rows, layout);

      form = Dark.Dialog(Bridge.AppName);
      const int width = 540;
      var stack = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true, BackColor = Theme.Bg };
      stack.Controls.Add(Dark.Title("Choose windows for “" + bridge.Layouts.Load().Current + "”"));
      stack.Controls.Add(Dark.Note("Check the windows to save, in the order you want them focused. The number shows the order; the last one ends up in front. Snap windows puts only these back where they are now.", width));

      var list = new FlowLayoutPanel
      {
        FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoScroll = true, BackColor = Theme.Card,
        Width = width, Height = Math.Min(Math.Max(rows.Count * 30 + 16, 64), 400), Padding = new Padding(8, 6, 8, 6), Margin = new Padding(0),
      };
      var boxes = new List<CheckBox>();
      var texts = new List<string>();
      Action renumber = () => { for (int i = 0; i < boxes.Count; i++) boxes[i].Text = order.Prefix(i) + texts[i]; };
      for (int i = 0; i < rows.Count; i++)
      {
        int row = i;
        var text = rows[i].App + (rows[i].Title.Length == 0 ? "" : " — " + rows[i].Title);
        if (!open[i]) text += "   (not open; keeps its saved spot)";
        texts.Add(text);
        var box = new CheckBox
        {
          AutoSize = false, Width = width - 44, Height = 28, AutoEllipsis = true, Checked = order.IsChecked(i),
          FlatStyle = FlatStyle.Flat, ForeColor = open[i] ? Theme.Text : Theme.Faint, BackColor = Theme.Card, Cursor = Cursors.Hand,
        };
        box.FlatAppearance.BorderColor = Theme.Muted;
        box.FlatAppearance.CheckedBackColor = Theme.Accent;
        box.FlatAppearance.MouseOverBackColor = Theme.CardHover;
        box.CheckedChanged += (s, e) => { if (box.Tag as string == "quiet") return; order.Set(row, box.Checked); renumber(); };
        boxes.Add(box);
        list.Controls.Add(box);
      }
      if (rows.Count == 0) list.Controls.Add(new Label { Text = "No open windows found.", AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(4, 8, 0, 0) });
      renumber();
      stack.Controls.Add(list);

      Action<bool> setAll = on =>
      {
        if (on) order.SelectAll(rows.Count); else order.SelectNone();
        // Update the boxes without their handlers re-ordering.
        for (int i = 0; i < boxes.Count; i++) SetChecked(boxes[i], order.IsChecked(i));
        renumber();
      };
      var all = Dark.Button("Select all");
      var none = Dark.Button("Select none");
      var cancel = Dark.Button("Cancel");
      var save = Dark.Button("Save selected", primary: true);
      cancel.DialogResult = DialogResult.Cancel;
      all.Click += (s, e) => setAll(true);
      none.Click += (s, e) => setAll(false);
      stack.Controls.Add(Dark.ButtonRow(width, new[] { all, none }, new[] { cancel, save }));
      form.Controls.Add(stack);
      form.AcceptButton = save;
      form.CancelButton = cancel;
      cancel.Click += (s, e) => form.Close();
      save.Click += (s, e) =>
      {
        var chosen = order.Order.Select(i => rows[i]).ToList();
        bridge.Layouts.SaveCurrentWindows(chosen);
        bridge.Log("Saved " + chosen.Count + " window" + (chosen.Count == 1 ? "" : "s") + " in \"" + bridge.Layouts.Load().Current + "\".");
        form.Close();
      };
      form.Show();
      form.Activate();
    }

    // Sets a checkbox without its CheckedChanged handler changing the order.
    static void SetChecked(CheckBox b, bool on)
    {
      if (b.Checked == on) return;
      b.Tag = "quiet";
      b.Checked = on;
      b.Tag = null;
    }
  }

  // Asks for a layout name (null on Cancel), or confirms a delete.
  static class NamePrompt
  {
    public static string Ask(string title, string message, string initial)
    {
      using (var f = Dark.Dialog(title))
      {
        const int width = 320;
        var stack = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true, BackColor = Theme.Bg };
        stack.Controls.Add(Dark.Title(title));
        stack.Controls.Add(Dark.Note(message, width));
        var box = new TextBox
        {
          Text = initial, Width = width, Margin = new Padding(0), BorderStyle = BorderStyle.FixedSingle,
          BackColor = Theme.Card, ForeColor = Theme.Text, Font = new Font("Segoe UI", 11f),
        };
        stack.Controls.Add(box);
        var ok = Dark.Button("OK", primary: true);
        var cancel = Dark.Button("Cancel");
        ok.DialogResult = DialogResult.OK;
        cancel.DialogResult = DialogResult.Cancel;
        stack.Controls.Add(Dark.ButtonRow(width, new Button[0], new[] { cancel, ok }));
        f.Controls.Add(stack);
        f.AcceptButton = ok;
        f.CancelButton = cancel;
        f.Shown += (s, e) => { f.Activate(); box.Focus(); box.SelectAll(); };
        return f.ShowDialog() == DialogResult.OK ? box.Text : null;
      }
    }

    public static bool Confirm(string title, string message, string action)
    {
      using (var f = Dark.Dialog(title))
      {
        const int width = 320;
        var stack = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, WrapContents = false, AutoSize = true, BackColor = Theme.Bg };
        stack.Controls.Add(Dark.Title(title));
        stack.Controls.Add(Dark.Note(message, width));
        var yes = Dark.Button(action, danger: true);
        var cancel = Dark.Button("Cancel");
        yes.DialogResult = DialogResult.OK;
        cancel.DialogResult = DialogResult.Cancel;
        stack.Controls.Add(Dark.ButtonRow(width, new Button[0], new[] { cancel, yes }));
        f.Controls.Add(stack);
        f.AcceptButton = cancel;   // Enter doesn't delete by accident
        f.CancelButton = cancel;
        f.Shown += (s, e) => { f.Activate(); cancel.Focus(); };
        return f.ShowDialog() == DialogResult.OK;
      }
    }
  }
}
