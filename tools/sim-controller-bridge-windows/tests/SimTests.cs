// End-to-end tests against the real robot simulator, using the same
// SimConnection and messages the Windows app sends. They check the robot code
// itself reacts, through its motor controller setpoints. Start the sim first
// (headless is fine; with the sim GUI, turn its DS off), quit any other
// bridge, then:
//   tools/sim-controller-bridge-windows/test.sh --sim

using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using SimControllerBridge;

static class SimTests
{
  const string TrapDoor = "SimDevice [SPARK MAX [6]]";   // trap door motor, CAN 6
  const string Drive = "SimDevice [SPARK MAX [11]]";     // a swerve drive motor
  const double OpenPosition = -0.167;                     // Constants.TrapDoor.kOpenPosition

  // Sends a joystick and the Driver Station state at 50 Hz, like the app, and
  // keeps the newest value of every field the sim reports.
  class Probe : IDisposable
  {
    public readonly SimConnection Sim = new SimConnection(() => "ws://localhost:3300/wpilibws");
    readonly Dictionary<string, Dictionary<string, object>> state = new Dictionary<string, Dictionary<string, object>>();
    readonly Thread sender;
    volatile bool running = true;
    public volatile JoystickState Pad = new JoystickState();
    public volatile bool Enabled;

    public Probe()
    {
      Sim.OnReceived += m =>
      {
        var o = Json.Obj(Json.Parse(m));
        var key = o["type"] + " [" + o["device"] + "]";
        lock (state)
        {
          if (!state.ContainsKey(key)) state[key] = new Dictionary<string, object>();
          foreach (var kv in Json.Obj(o["data"])) state[key][kv.Key] = kv.Value;
        }
      };
      Sim.Start();
      CoreTests.Wait(() => Sim.Connected, "connects to the sim at ws://localhost:3300", 15000);
      sender = new Thread(() =>
      {
        while (running)
        {
          Sim.Send(Pad.Message(0));
          Sim.Send(DriverStation.Message(Enabled, Mode.Teleop, "blue1"));
          Thread.Sleep(20);
        }
      }) { IsBackground = true };
      sender.Start();
    }

    public double Value(string device, string field)
    {
      lock (state)
      {
        Dictionary<string, object> d;
        object v;
        return state.TryGetValue(device, out d) && d.TryGetValue(field, out v) ? Convert.ToDouble(v) : double.NaN;
      }
    }

    public void WaitFor(Func<bool> condition, string what, int ms = 4000)
    {
      try { CoreTests.Wait(condition, what, ms); }
      catch (Exception e)
      {
        throw new Exception(e.Message + " (trap door setpoint " + Value(TrapDoor, "<Setpoint") + ", drive setpoint " + Value(Drive, "<Setpoint") + ")");
      }
    }

    public void Dispose()
    {
      running = false;
      sender.Join();
      Pad = new JoystickState();
      Enabled = false;
      Sim.SendNow(new[] { Pad.Message(0), DriverStation.Message(false, Mode.Teleop, "blue1") }, 1000);
      Sim.Stop();
    }
  }

  public static void LeftTriggerOpensAndClosesTheTrapDoor()
  {
    using (var p = new Probe())
    {
      p.Enabled = true;
      p.WaitFor(() => Math.Abs(p.Value(TrapDoor, "<Setpoint")) < 0.01, "door closed to start");
      var pad = new JoystickState();
      pad.Axes[2] = 1;   // driver left trigger held
      p.Pad = pad;
      p.WaitFor(() => Math.Abs(p.Value(TrapDoor, "<Setpoint") - OpenPosition) < 0.01, "door opens while LT is held");
      p.Pad = new JoystickState();
      p.WaitFor(() => Math.Abs(p.Value(TrapDoor, "<Setpoint")) < 0.01, "door closes on release");
    }
  }

  public static void LeftStickDrivesWhenEnabled()
  {
    using (var p = new Probe())
    {
      p.Enabled = true;
      FullSpeedForward(p);  // left stick fully forward
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) > 4.0, "drive motor commanded near 15 ft/s (4.57 m/s)");
      p.Pad = new JoystickState();
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) < 0.1, "stops when the stick is released");
    }
  }

  // Presses a button for 0.2 s, then releases it for 0.2 s, so the robot sees both.
  static void Tap(Probe p, JoystickState held, int button)
  {
    var down = new JoystickState { Axes = (double[])held.Axes.Clone() };
    down.Buttons[button] = true;
    p.Pad = down;
    Thread.Sleep(200);
    p.Pad = held;
    Thread.Sleep(200);
  }

  // Earlier runs can leave the robot in slow mode: drive forward and switch it off if needed.
  static void FullSpeedForward(Probe p)
  {
    var forward = new JoystickState();
    forward.Axes[1] = -1;
    p.Pad = forward;
    p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) > 0.8, "driving forward");
    Thread.Sleep(200);
    if (Math.Abs(p.Value(Drive, "<Setpoint")) < 4.0) Tap(p, forward, 3);
  }

  public static void SlowModeButtonChangesDriveSpeed()
  {
    using (var p = new Probe())
    {
      p.Enabled = true;
      FullSpeedForward(p);
      var forward = p.Pad;
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) > 4.0, "full speed first");
      // Y (button 4) toggles slow mode: 20% of 15 ft/s = 3 ft/s = 0.91 m/s.
      Tap(p, forward, 3);
      p.WaitFor(() => { var v = Math.Abs(p.Value(Drive, "<Setpoint")); return v > 0.8 && v < 1.0; }, "slow mode ~0.91 m/s");
      Tap(p, forward, 3);
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) > 4.0, "back to full speed");
      p.Pad = new JoystickState();
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) < 0.1, "stopped");
    }
  }

  public static void DisabledRobotDoesNotDrive()
  {
    using (var p = new Probe())
    {
      p.Enabled = true;
      FullSpeedForward(p);
      p.Pad = new JoystickState();
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) < 0.1, "stopped while enabled with sticks centered");
      p.Enabled = false;
      Thread.Sleep(300);
      var pad = new JoystickState();
      pad.Axes[1] = -1;
      p.Pad = pad;
      Thread.Sleep(1500);
      double v = p.Value(Drive, "<Setpoint");
      Check.True(Math.Abs(v) < 0.1, "no drive command while disabled (got " + v + ")");
      p.Enabled = true;
      p.WaitFor(() => Math.Abs(p.Value(Drive, "<Setpoint")) > 4.0, "drives once enabled again");
    }
  }
}
