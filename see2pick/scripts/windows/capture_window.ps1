param([string]$Title, [string]$Out, [int]$Inset = 34)  # Inset: crop transparent WSLg margin around the window
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System; using System.Text; using System.Runtime.InteropServices;
public class W {
  public delegate bool EnumProc(IntPtr h, IntPtr p);
  [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc f, IntPtr p);
  [DllImport("user32.dll")] public static extern int GetWindowText(IntPtr h, StringBuilder s, int n);
  [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr h);
  [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr h, int c);
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("dwmapi.dll")] public static extern int DwmGetWindowAttribute(IntPtr h, int a, out RECT r, int n);
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L, T, R, B; }
  public static IntPtr Find(string t) { IntPtr found = IntPtr.Zero;
    EnumWindows((h, p) => { var sb = new StringBuilder(512); GetWindowText(h, sb, 512);
      if (IsWindowVisible(h) && sb.ToString().Contains(t)) { found = h; return false; } return true; }, IntPtr.Zero);
    return found; }
}
"@
[W]::SetProcessDPIAware() | Out-Null
$h = [W]::Find($Title); if ($h -eq [IntPtr]::Zero) { "not found: $Title"; exit 1 }
[W]::ShowWindow($h, 9) | Out-Null; [W]::SetForegroundWindow($h) | Out-Null; Start-Sleep -Milliseconds 1500
$r = New-Object W+RECT; [W]::DwmGetWindowAttribute($h, 9, [ref]$r, 16) | Out-Null  # 9 = DWMWA_EXTENDED_FRAME_BOUNDS
$r.L += $Inset; $r.T += $Inset; $r.R -= $Inset; $r.B -= $Inset
$w = $r.R - $r.L; $hh = $r.B - $r.T
$bmp = New-Object System.Drawing.Bitmap $w, $hh
$g = [System.Drawing.Graphics]::FromImage($bmp); $g.CopyFromScreen($r.L, $r.T, 0, 0, $bmp.Size)
$bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png); "saved $Out ${w}x${hh}"
