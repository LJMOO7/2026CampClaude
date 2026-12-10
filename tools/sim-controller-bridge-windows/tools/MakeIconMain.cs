// Entry point for the build step that draws the exe's icon (see build.sh).
static class MakeIconMain
{
  static int Main(string[] args) { return SimControllerBridge.MakeIcon.Run(args[0]); }
}
