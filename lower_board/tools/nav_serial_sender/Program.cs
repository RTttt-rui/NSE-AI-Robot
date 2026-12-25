using System.ComponentModel;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace NavSerialSender;

internal static class Program
{
    [STAThread]
    private static void Main()
    {
        ApplicationConfiguration.Initialize();
        Application.Run(new MainForm());
    }
}

internal sealed class MainForm : Form
{
    private const byte FrameHeader = 0xA5;
    private const int FrameSize = 15;
    private const int ChecksumLength = 13;
    private const float SpeedMinMps = -2.5f;
    private const float SpeedMaxMps = 2.5f;

    private readonly TextBox comTextBox = new();
    private readonly Button openButton = new();
    private readonly TrackBar vxTrackBar = new();
    private readonly TrackBar vyTrackBar = new();
    private readonly Label vxValueLabel = new();
    private readonly Label vyValueLabel = new();
    private readonly NumericUpDown intervalBox = new();
    private readonly Button autoButton = new();
    private readonly Button sendOnceButton = new();
    private readonly Button zeroButton = new();
    private readonly TextBox frameTextBox = new();
    private readonly Label statusLabel = new();
    private readonly System.Windows.Forms.Timer sendTimer = new();
    private readonly SerialWriter serialWriter = new();

    public MainForm()
    {
        Text = "导航串口测试发送端";
        ClientSize = new Size(640, 410);
        FormBorderStyle = FormBorderStyle.FixedSingle;
        MaximizeBox = false;
        Font = new Font("Microsoft YaHei UI", 9F, FontStyle.Regular, GraphicsUnit.Point);

        CreateControls();
        WireEvents();
        UpdateSpeedLabels();
        UpdateFramePreview();
    }

    private void CreateControls()
    {
        Controls.Add(CreateLabel("COM口", 20, 22, 55, 24));
        comTextBox.SetBounds(75, 18, 95, 27);
        comTextBox.Text = "COM6";
        Controls.Add(comTextBox);

        openButton.SetBounds(185, 17, 90, 29);
        openButton.Text = "打开串口";
        Controls.Add(openButton);

        Controls.Add(CreateLabel("115200-8N1, no flow control", 295, 22, 240, 24));

        Controls.Add(CreateLabel("vx 前进速度", 20, 78, 100, 24));
        ConfigureTrackBar(vxTrackBar, 120, 68);
        Controls.Add(vxTrackBar);
        vxValueLabel.SetBounds(465, 78, 130, 24);
        Controls.Add(vxValueLabel);

        Controls.Add(CreateLabel("vy 左移速度", 20, 138, 100, 24));
        ConfigureTrackBar(vyTrackBar, 120, 128);
        Controls.Add(vyTrackBar);
        vyValueLabel.SetBounds(465, 138, 130, 24);
        Controls.Add(vyValueLabel);

        Controls.Add(CreateLabel("发送周期(ms)", 20, 205, 100, 24));
        intervalBox.SetBounds(120, 200, 70, 27);
        intervalBox.Minimum = 10;
        intervalBox.Maximum = 1000;
        intervalBox.Value = 50;
        intervalBox.Increment = 10;
        Controls.Add(intervalBox);

        autoButton.SetBounds(210, 198, 120, 30);
        autoButton.Text = "开始周期发送";
        Controls.Add(autoButton);

        sendOnceButton.SetBounds(345, 198, 90, 30);
        sendOnceButton.Text = "单次发送";
        Controls.Add(sendOnceButton);

        zeroButton.SetBounds(450, 198, 70, 30);
        zeroButton.Text = "归零";
        Controls.Add(zeroButton);

        Controls.Add(CreateLabel("当前帧", 20, 265, 70, 24));
        frameTextBox.SetBounds(90, 260, 510, 28);
        frameTextBox.ReadOnly = true;
        frameTextBox.TabStop = false;
        Controls.Add(frameTextBox);

        Controls.Add(CreateLabel("状态", 20, 320, 70, 24));
        statusLabel.SetBounds(90, 320, 510, 24);
        statusLabel.Text = "未打开串口";
        Controls.Add(statusLabel);
    }

    private static Label CreateLabel(string text, int x, int y, int width, int height)
    {
        return new Label
        {
            Text = text,
            AutoSize = false,
            TextAlign = ContentAlignment.MiddleLeft,
            Bounds = new Rectangle(x, y, width, height),
        };
    }

    private static void ConfigureTrackBar(TrackBar trackBar, int x, int y)
    {
        trackBar.SetBounds(x, y, 330, 45);
        trackBar.Minimum = -250;
        trackBar.Maximum = 250;
        trackBar.TickFrequency = 50;
        trackBar.SmallChange = 1;
        trackBar.LargeChange = 10;
        trackBar.Value = 0;
    }

    private void WireEvents()
    {
        vxTrackBar.Scroll += (_, _) =>
        {
            UpdateSpeedLabels();
            UpdateFramePreview();
        };
        vyTrackBar.Scroll += (_, _) =>
        {
            UpdateSpeedLabels();
            UpdateFramePreview();
        };
        openButton.Click += (_, _) => ToggleSerial();
        autoButton.Click += (_, _) => ToggleAutoSend();
        sendOnceButton.Click += (_, _) => SendFrame();
        zeroButton.Click += (_, _) => ZeroSpeed();
        sendTimer.Tick += (_, _) => SendFrame();
        FormClosing += (_, _) => serialWriter.Dispose();
    }

    private float Vx => vxTrackBar.Value / 100.0f;
    private float Vy => vyTrackBar.Value / 100.0f;

    private void UpdateSpeedLabels()
    {
        vxValueLabel.Text = $"vx = {Vx:F2} m/s";
        vyValueLabel.Text = $"vy = {Vy:F2} m/s";
    }

    private void ToggleSerial()
    {
        if (serialWriter.IsOpen)
        {
            StopAutoSend("串口已关闭");
            serialWriter.Dispose();
            openButton.Text = "打开串口";
            return;
        }

        OpenSerialFromUi();
    }

    private bool OpenSerialFromUi()
    {
        try
        {
            serialWriter.Open(comTextBox.Text.Trim());
            openButton.Text = "关闭串口";
            statusLabel.Text = $"已打开 {comTextBox.Text.Trim()}, 115200-8N1";
            return true;
        }
        catch (Exception ex)
        {
            statusLabel.Text = $"打开失败: {ex.Message}";
            return false;
        }
    }

    private void ToggleAutoSend()
    {
        if (sendTimer.Enabled)
        {
            StopAutoSend("周期发送已停止");
            return;
        }

        if (!serialWriter.IsOpen && !OpenSerialFromUi())
            return;

        sendTimer.Interval = (int)intervalBox.Value;
        sendTimer.Start();
        autoButton.Text = "停止发送";
        statusLabel.Text = "周期发送中";
    }

    private void StopAutoSend(string status)
    {
        sendTimer.Stop();
        autoButton.Text = "开始周期发送";
        statusLabel.Text = status;
    }

    private void ZeroSpeed()
    {
        vxTrackBar.Value = 0;
        vyTrackBar.Value = 0;
        UpdateSpeedLabels();
        UpdateFramePreview();

        if (serialWriter.IsOpen)
            SendFrame();
    }

    private void UpdateFramePreview()
    {
        byte[] frame = BuildFrame(Vx, Vy, out ushort checksum);
        frameTextBox.Text = $"{ToHex(frame)}  checksum=0x{checksum:X4}";
    }

    private void SendFrame()
    {
        byte[] frame = BuildFrame(Vx, Vy, out ushort checksum);
        frameTextBox.Text = $"{ToHex(frame)}  checksum=0x{checksum:X4}";

        if (!serialWriter.IsOpen)
        {
            statusLabel.Text = "串口未打开，未发送";
            return;
        }

        try
        {
            serialWriter.Write(frame);
            statusLabel.Text = $"已发送: vx={Vx:F2}, vy={Vy:F2}";
        }
        catch (Exception ex)
        {
            statusLabel.Text = $"发送失败: {ex.Message}";
        }
    }

    private static byte[] BuildFrame(float vx, float vy, out ushort checksum)
    {
        vx = Math.Clamp(vx, SpeedMinMps, SpeedMaxMps);
        vy = Math.Clamp(vy, SpeedMinMps, SpeedMaxMps);

        byte[] frame = new byte[FrameSize];
        frame[0] = FrameHeader;
        WriteFloatLittleEndian(frame, 1, vx);
        WriteFloatLittleEndian(frame, 5, vy);
        WriteFloatLittleEndian(frame, 9, 0.0f);

        checksum = 0;
        for (int i = 0; i < ChecksumLength; i++)
            checksum += frame[i];

        frame[13] = (byte)(checksum & 0xFF);
        frame[14] = (byte)((checksum >> 8) & 0xFF);
        return frame;
    }

    private static void WriteFloatLittleEndian(byte[] frame, int offset, float value)
    {
        byte[] bytes = BitConverter.GetBytes(value);

        if (!BitConverter.IsLittleEndian)
            Array.Reverse(bytes);

        Buffer.BlockCopy(bytes, 0, frame, offset, sizeof(float));
    }

    private static string ToHex(byte[] frame)
    {
        return string.Join(" ", frame.Select(value => value.ToString("X2")));
    }
}

internal sealed class SerialWriter : IDisposable
{
    private SafeFileHandle? handle;

    public bool IsOpen => handle is { IsInvalid: false, IsClosed: false };

    public void Open(string portName)
    {
        if (string.IsNullOrWhiteSpace(portName))
            throw new ArgumentException("请输入串口号，例如 COM6");

        Dispose();

        string deviceName = NormalizePortName(portName);
        handle = NativeMethods.CreateFile(
            deviceName,
            NativeMethods.GenericRead | NativeMethods.GenericWrite,
            0,
            IntPtr.Zero,
            NativeMethods.OpenExisting,
            0,
            IntPtr.Zero);

        if (handle.IsInvalid)
            throw new Win32Exception(Marshal.GetLastWin32Error());

        if (!NativeMethods.SetupComm(handle, 1024, 1024))
            throw new Win32Exception(Marshal.GetLastWin32Error());

        NativeMethods.PurgeComm(handle, NativeMethods.PurgeRxClear | NativeMethods.PurgeTxClear);
        Configure1152008N1(handle);
    }

    public void Write(byte[] data)
    {
        if (!IsOpen || handle == null)
            throw new InvalidOperationException("串口未打开");

        if (!NativeMethods.WriteFile(handle, data, (uint)data.Length, out uint written, IntPtr.Zero))
            throw new Win32Exception(Marshal.GetLastWin32Error());

        if (written != data.Length)
            throw new IOException($"只写入 {written}/{data.Length} 字节");
    }

    public void Dispose()
    {
        if (handle != null)
        {
            handle.Dispose();
            handle = null;
        }
    }

    private static string NormalizePortName(string portName)
    {
        if (portName.StartsWith(@"\\.\", StringComparison.Ordinal))
            return portName;

        return @"\\.\" + portName;
    }

    private static void Configure1152008N1(SafeFileHandle serialHandle)
    {
        NativeMethods.Dcb dcb = new()
        {
            DCBlength = (uint)Marshal.SizeOf<NativeMethods.Dcb>(),
            BaudRate = 115200,
            Flags = NativeMethods.DcbFlagBinary,
            ByteSize = 8,
            Parity = NativeMethods.NoParity,
            StopBits = NativeMethods.OneStopBit,
        };

        if (!NativeMethods.SetCommState(serialHandle, ref dcb))
            throw new Win32Exception(Marshal.GetLastWin32Error());

        NativeMethods.CommTimeouts timeouts = new()
        {
            ReadIntervalTimeout = 1,
            ReadTotalTimeoutConstant = 1,
            WriteTotalTimeoutConstant = 50,
        };

        if (!NativeMethods.SetCommTimeouts(serialHandle, ref timeouts))
            throw new Win32Exception(Marshal.GetLastWin32Error());
    }
}

internal static partial class NativeMethods
{
    public const uint GenericRead = 0x80000000;
    public const uint GenericWrite = 0x40000000;
    public const uint OpenExisting = 3;
    public const uint PurgeTxClear = 0x0004;
    public const uint PurgeRxClear = 0x0008;
    public const uint DcbFlagBinary = 0x00000001;
    public const byte NoParity = 0;
    public const byte OneStopBit = 0;

    [StructLayout(LayoutKind.Sequential)]
    public struct Dcb
    {
        public uint DCBlength;
        public uint BaudRate;
        public uint Flags;
        public ushort wReserved;
        public ushort XonLim;
        public ushort XoffLim;
        public byte ByteSize;
        public byte Parity;
        public byte StopBits;
        public byte XonChar;
        public byte XoffChar;
        public byte ErrorChar;
        public byte EofChar;
        public byte EvtChar;
        public ushort wReserved1;
    }

    [StructLayout(LayoutKind.Sequential)]
    public struct CommTimeouts
    {
        public uint ReadIntervalTimeout;
        public uint ReadTotalTimeoutMultiplier;
        public uint ReadTotalTimeoutConstant;
        public uint WriteTotalTimeoutMultiplier;
        public uint WriteTotalTimeoutConstant;
    }

    [LibraryImport("kernel32.dll", EntryPoint = "CreateFileW", SetLastError = true, StringMarshalling = StringMarshalling.Utf16)]
    public static partial SafeFileHandle CreateFile(
        string lpFileName,
        uint dwDesiredAccess,
        uint dwShareMode,
        IntPtr lpSecurityAttributes,
        uint dwCreationDisposition,
        uint dwFlagsAndAttributes,
        IntPtr hTemplateFile);

    [LibraryImport("kernel32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    public static partial bool SetupComm(SafeFileHandle hFile, uint dwInQueue, uint dwOutQueue);

    [LibraryImport("kernel32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    public static partial bool PurgeComm(SafeFileHandle hFile, uint dwFlags);

    [LibraryImport("kernel32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    public static partial bool SetCommState(SafeFileHandle hFile, ref Dcb lpDCB);

    [LibraryImport("kernel32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    public static partial bool SetCommTimeouts(SafeFileHandle hFile, ref CommTimeouts lpCommTimeouts);

    [LibraryImport("kernel32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    public static partial bool WriteFile(
        SafeFileHandle hFile,
        byte[] lpBuffer,
        uint nNumberOfBytesToWrite,
        out uint lpNumberOfBytesWritten,
        IntPtr lpOverlapped);
}
