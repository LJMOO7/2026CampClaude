// A virtual Xbox 360 controller for the real Driver Station.
//
// The real Driver Station reads controllers itself and shows a generic pad as
// only 4 axes (no triggers, right stick on axes 2 and 3), which the robot code
// reads wrongly. With "virtualXboxPad" on, this app reads the controller (and
// keyboard) through SDL, which already maps everything to the Xbox layout, and
// plays it back through a virtual Xbox 360 controller made with the ViGEmBus
// driver (https://github.com/nefarius/ViGEmBus; install it once). The Driver
// Station then sees "Controller (XBOX 360 For Windows)" with 6 axes.

using System;
using Nefarius.ViGEm.Client;
using Nefarius.ViGEm.Client.Targets;
using Nefarius.ViGEm.Client.Targets.Xbox360;

namespace SimControllerBridge
{
  class VirtualPad : IDisposable
  {
    ViGEmClient client;
    IXbox360Controller pad;
    public DateTime CreatedAt;

    // Each slot gets its own USB ids so the Driver Station can show a different, short name
    // for each (Windows keeps the name per VID/PID, in the registry's joystick OEM list).
    static readonly ushort[] ProductIds = { 0x028F, 0x02A1 };
    const ushort VendorId = 0x045E;

    // True for the USB ids the bridge gives its virtual pads.
    public static bool IsOurs(ushort vendor, ushort product)
    {
      return vendor == VendorId && Array.IndexOf(ProductIds, product) >= 0;
    }

    static void SetDisplayName(ushort product, string name)
    {
      try
      {
        using (var k = Microsoft.Win32.Registry.CurrentUser.CreateSubKey(
          @"System\CurrentControlSet\Control\MediaProperties\PrivateProperties\Joystick\OEM\VID_" + VendorId.ToString("X4") + "&PID_" + product.ToString("X4")))
          k.SetValue("OEMName", name);
      }
      catch (Exception) { }   // the default name is fine if this isn't allowed
    }

    // Throws if the ViGEmBus driver isn't installed. slot 0 = driver, 1 = operator.
    public VirtualPad(int slot, string name)
    {
      client = new ViGEmClient();
      ushort product = ProductIds[Math.Min(slot, ProductIds.Length - 1)];
      SetDisplayName(product, name);
      pad = client.CreateXbox360Controller(VendorId, product);
      pad.AutoSubmitReport = false;
      pad.Connect();
      CreatedAt = DateTime.UtcNow;
    }

    static short Stick(double v) { return (short)Math.Round(Math.Max(-1.0, Math.Min(1.0, v)) * 32767.0); }
    static byte Trigger(double v) { return (byte)Math.Round(Math.Max(0.0, Math.Min(1.0, v)) * 255.0); }

    // Same layout the bridge sends the simulator: axes LX, LY, LT, RT, RX, RY
    // (Y down is +, like WPILib), buttons A B X Y LB RB Back Start LS RS, and a POV angle.
    public void Send(JoystickState s)
    {
      var a = s.Axes;
      pad.SetAxisValue(Xbox360Axis.LeftThumbX, Stick(a[0]));
      pad.SetAxisValue(Xbox360Axis.LeftThumbY, Stick(-a[1]));
      pad.SetSliderValue(Xbox360Slider.LeftTrigger, Trigger(a[2]));
      pad.SetSliderValue(Xbox360Slider.RightTrigger, Trigger(a[3]));
      pad.SetAxisValue(Xbox360Axis.RightThumbX, Stick(a[4]));
      pad.SetAxisValue(Xbox360Axis.RightThumbY, Stick(-a[5]));
      var b = s.Buttons;
      pad.SetButtonState(Xbox360Button.A, b[0]);
      pad.SetButtonState(Xbox360Button.B, b[1]);
      pad.SetButtonState(Xbox360Button.X, b[2]);
      pad.SetButtonState(Xbox360Button.Y, b[3]);
      pad.SetButtonState(Xbox360Button.LeftShoulder, b[4]);
      pad.SetButtonState(Xbox360Button.RightShoulder, b[5]);
      pad.SetButtonState(Xbox360Button.Back, b[6]);
      pad.SetButtonState(Xbox360Button.Start, b[7]);
      pad.SetButtonState(Xbox360Button.LeftThumb, b[8]);
      pad.SetButtonState(Xbox360Button.RightThumb, b[9]);
      int p = s.Pov;
      pad.SetButtonState(Xbox360Button.Up, p == 0 || p == 45 || p == 315);
      pad.SetButtonState(Xbox360Button.Right, p == 45 || p == 90 || p == 135);
      pad.SetButtonState(Xbox360Button.Down, p == 135 || p == 180 || p == 225);
      pad.SetButtonState(Xbox360Button.Left, p == 225 || p == 270 || p == 315);
      pad.SubmitReport();
    }

    public void Dispose()
    {
      try { if (pad != null) pad.Disconnect(); } catch (Exception) { }
      try { if (client != null) client.Dispose(); } catch (Exception) { }
      pad = null; client = null;
    }
  }
}
