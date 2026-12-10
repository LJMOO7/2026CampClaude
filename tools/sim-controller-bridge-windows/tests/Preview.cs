// Renders the pop-up to PNG files, to check its look without Windows:
//   tools/sim-controller-bridge-windows/preview.sh  -> build/preview-*.png
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Imaging;
using SimControllerBridge;

static class Preview
{
  static void Render(PopupModel m, string hover, string path)
  {
    const float scale = 2f;
    var hits = new List<Hit>();
    float h;
    using (var probe = new Bitmap(1, 1)) using (var g = Graphics.FromImage(probe)) h = PopupPainter.Paint(g, m, hover, hits);
    using (var bmp = new Bitmap((int)(PopupPainter.Width * scale), (int)(h * scale)))
    using (var g = Graphics.FromImage(bmp))
    {
      g.ScaleTransform(scale, scale);
      g.Clear(Theme.Bg);
      PopupPainter.Paint(g, m, hover, hits);
      bmp.Save(path, ImageFormat.Png);
    }
  }

  static int Main(string[] args)
  {
    var m = new PopupModel
    {
      Connected = true, Enabled = true, Mode = Mode.Teleop, Station = "blue2",
      LayoutName = "Layout 1", LayoutInfo = "2 windows (elastic_dashboard, java)", LayoutCount = 2,
      Last = "Snapped 2 windows.",
    };
    m.Devices.Add(new KeyValuePair<string, string>("Joystick 0", "Xbox Series X Controller"));
    m.Devices.Add(new KeyValuePair<string, string>("Joystick 1", "keyboard"));
    Render(m, "snap", args[0] + "/preview-enabled.png");
    var d = new PopupModel { Connected = false, Enabled = false, Mode = Mode.Autonomous, Station = "red1", LayoutInfo = "No windows chosen yet." };
    d.Devices.Add(new KeyValuePair<string, string>("Joystick 0", "keyboard"));
    d.Warnings.Add("Unknown key names in settings: zz");
    Render(d, "mode:Test", args[0] + "/preview-nosim.png");
    return 0;
  }
}
