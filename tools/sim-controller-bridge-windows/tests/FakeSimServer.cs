// A tiny WebSocket server that stands in for the robot simulator's
// halsim_ws_server: accepts clients, records every text message, and streams a
// message back now and then like the real sim does.

using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Net;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text;
using System.Threading;

class FakeSimServer : IDisposable
{
  readonly TcpListener listener;
  readonly List<TcpClient> clients = new List<TcpClient>();
  readonly ConcurrentQueue<string> received = new ConcurrentQueue<string>();
  volatile bool running = true;

  public readonly int Port;
  public string Url { get { return "ws://127.0.0.1:" + Port + "/wpilibws"; } }
  public List<string> Received { get { return received.ToList(); } }

  public static int FreePort()
  {
    var l = new TcpListener(IPAddress.Loopback, 0);
    l.Start();
    int p = ((IPEndPoint)l.LocalEndpoint).Port;
    l.Stop();
    return p;
  }

  public FakeSimServer(int port = 0)
  {
    listener = new TcpListener(IPAddress.Loopback, port);
    listener.Start();
    Port = ((IPEndPoint)listener.LocalEndpoint).Port;
    new Thread(AcceptLoop) { IsBackground = true }.Start();
  }

  void AcceptLoop()
  {
    while (running)
    {
      TcpClient c;
      try { c = listener.AcceptTcpClient(); } catch (Exception) { return; }
      lock (clients) clients.Add(c);
      new Thread(() => Serve(c)) { IsBackground = true }.Start();
    }
  }

  void Serve(TcpClient c)
  {
    try
    {
      var s = c.GetStream();
      var header = new StringBuilder();
      while (!header.ToString().EndsWith("\r\n\r\n")) header.Append((char)s.ReadByte());
      var key = header.ToString().Split(new[] { "\r\n" }, StringSplitOptions.None)
        .First(l => l.StartsWith("Sec-WebSocket-Key:", StringComparison.OrdinalIgnoreCase)).Split(':')[1].Trim();
      var accept = Convert.ToBase64String(SHA1.Create().ComputeHash(Encoding.ASCII.GetBytes(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11")));
      var reply = Encoding.ASCII.GetBytes("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: " + accept + "\r\n\r\n");
      s.Write(reply, 0, reply.Length);
      SendText(s, "{\"type\":\"RoboRIO\",\"device\":\"\",\"data\":{\"<vin_voltage\":12.0}}");
      while (running)
      {
        int b0 = s.ReadByte(), b1 = s.ReadByte();
        if (b0 < 0 || b1 < 0) return;
        int opcode = b0 & 0x0F;
        long len = b1 & 0x7F;
        if (len == 126) len = (s.ReadByte() << 8) | s.ReadByte();
        else if (len == 127) { len = 0; for (int i = 0; i < 8; i++) len = (len << 8) | (uint)s.ReadByte(); }
        var mask = new byte[4];
        if ((b1 & 0x80) != 0) ReadExactly(s, mask);
        var payload = new byte[len];
        ReadExactly(s, payload);
        if ((b1 & 0x80) != 0) for (int i = 0; i < payload.Length; i++) payload[i] ^= mask[i % 4];
        if (opcode == 8) return;           // close
        if (opcode == 1) received.Enqueue(Encoding.UTF8.GetString(payload));
      }
    }
    catch (Exception) { }
    finally { try { c.Close(); } catch (Exception) { } }
  }

  static void ReadExactly(Stream s, byte[] buf)
  {
    int off = 0;
    while (off < buf.Length)
    {
      int n = s.Read(buf, off, buf.Length - off);
      if (n <= 0) throw new EndOfStreamException();
      off += n;
    }
  }

  static void SendText(Stream s, string text)
  {
    var p = Encoding.UTF8.GetBytes(text);
    var frame = new List<byte> { 0x81 };
    if (p.Length < 126) frame.Add((byte)p.Length);
    else { frame.Add(126); frame.Add((byte)(p.Length >> 8)); frame.Add((byte)p.Length); }
    frame.AddRange(p);
    s.Write(frame.ToArray(), 0, frame.Count);
  }

  // Like the sim quitting: every connection drops.
  public void DropClients()
  {
    lock (clients) { foreach (var c in clients) try { c.Close(); } catch (Exception) { } clients.Clear(); }
  }

  public void Dispose()
  {
    running = false;
    listener.Stop();
    DropClients();
  }
}
