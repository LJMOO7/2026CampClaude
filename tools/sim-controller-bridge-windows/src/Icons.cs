// The app's game controller icon, drawn in code, in three states like the
// macOS menu bar icon: filled = robot enabled, outline = disabled,
// slashed = no simulator.

using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;

namespace SimControllerBridge
{
  enum IconState { Enabled, Disabled, NoSim }

  static class Icons
  {
    static readonly Color Blue = Color.FromArgb(0x1f, 0x5b, 0xd6);
    static readonly Color Gray = Color.FromArgb(0x8a, 0x94, 0xa6);
    static readonly Color Red = Color.FromArgb(0xd6, 0x3a, 0x2f);

    static GraphicsPath ControllerShape(float s)
    {
      // A game pad outline in a 64x64 box, scaled to s.
      float k = s / 64f;
      var p = new GraphicsPath();
      p.AddBezier(18 * k, 16 * k, 10 * k, 16 * k, 6 * k, 22 * k, 5 * k, 30 * k);
      p.AddBezier(5 * k, 30 * k, 3 * k, 40 * k, 2 * k, 50 * k, 7 * k, 53 * k);
      p.AddBezier(7 * k, 53 * k, 12 * k, 56 * k, 17 * k, 50 * k, 21 * k, 44 * k);
      p.AddLine(21 * k, 44 * k, 43 * k, 44 * k);
      p.AddBezier(43 * k, 44 * k, 47 * k, 50 * k, 52 * k, 56 * k, 57 * k, 53 * k);
      p.AddBezier(57 * k, 53 * k, 62 * k, 50 * k, 61 * k, 40 * k, 59 * k, 30 * k);
      p.AddBezier(59 * k, 30 * k, 58 * k, 22 * k, 54 * k, 16 * k, 46 * k, 16 * k);
      p.CloseFigure();
      return p;
    }

    public static Bitmap Draw(IconState state, int size)
    {
      var bmp = new Bitmap(size, size, PixelFormat.Format32bppArgb);
      using (var g = Graphics.FromImage(bmp))
      {
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.Clear(Color.Transparent);
        float k = size / 64f;
        float stroke = Math.Max(1.5f, 4.5f * k);
        using (var shape = ControllerShape(size))
        {
          Color main = state == IconState.Enabled ? Blue : state == IconState.Disabled ? Blue : Gray;
          using (var fill = new SolidBrush(state == IconState.Enabled ? Blue : Color.White))
            g.FillPath(fill, shape);
          using (var pen = new Pen(main, stroke) { LineJoin = LineJoin.Round })
            g.DrawPath(pen, shape);
          // D-pad and buttons.
          Color detail = state == IconState.Enabled ? Color.White : main;
          using (var b = new SolidBrush(detail))
          {
            g.FillRectangle(b, 14 * k, 27 * k, 12 * k, 4 * k);
            g.FillRectangle(b, 18 * k, 23 * k, 4 * k, 12 * k);
            g.FillEllipse(b, 41 * k, 22 * k, 6 * k, 6 * k);
            g.FillEllipse(b, 47 * k, 29 * k, 6 * k, 6 * k);
          }
          if (state == IconState.NoSim)
          {
            using (var white = new Pen(Color.White, stroke * 2.2f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
              g.DrawLine(white, 8 * k, 8 * k, 56 * k, 58 * k);
            using (var slash = new Pen(Red, stroke * 1.2f) { StartCap = LineCap.Round, EndCap = LineCap.Round })
              g.DrawLine(slash, 8 * k, 8 * k, 56 * k, 58 * k);
          }
        }
      }
      return bmp;
    }

    // A multi-size .ico (PNG entries), so Windows picks a sharp size everywhere.
    public static byte[] IcoBytes(IconState state)
    {
      int[] sizes = { 16, 20, 24, 32, 40, 48, 64, 256 };
      var pngs = new List<byte[]>();
      foreach (int s in sizes)
        using (var bmp = Draw(state, s))
        using (var ms = new MemoryStream()) { bmp.Save(ms, ImageFormat.Png); pngs.Add(ms.ToArray()); }
      using (var ms = new MemoryStream())
      using (var w = new BinaryWriter(ms))
      {
        w.Write((short)0); w.Write((short)1); w.Write((short)sizes.Length);
        int offset = 6 + 16 * sizes.Length;
        for (int i = 0; i < sizes.Length; i++)
        {
          w.Write((byte)(sizes[i] >= 256 ? 0 : sizes[i]));
          w.Write((byte)(sizes[i] >= 256 ? 0 : sizes[i]));
          w.Write((byte)0); w.Write((byte)0);
          w.Write((short)1); w.Write((short)32);
          w.Write(pngs[i].Length); w.Write(offset);
          offset += pngs[i].Length;
        }
        foreach (var p in pngs) w.Write(p);
        w.Flush();
        return ms.ToArray();
      }
    }

    public static Icon Make(IconState state)
    {
      return new Icon(new MemoryStream(IcoBytes(state)));
    }
  }
}
