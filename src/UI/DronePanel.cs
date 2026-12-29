using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Windows.Forms;
using SDRSharp.Common;
using SDRSharp.DroneId.Core;
using SDRSharp.DroneId.Location;
using SDRSharp.Radio;

namespace SDRSharp.DroneId.UI;

public sealed class DronePanel : UserControl
{
    private static readonly TimeSpan ForgetAfter = TimeSpan.FromMinutes(5);

    private sealed record Choice(string Text, double Hz, bool Scan = false, bool With58 = false)
    {
        public override string ToString() => Text;
    }

    private static readonly Choice[] Choices =
    [
        new("Scan 2.4 GHz", 0, true),
        new("Scan 2.4 and 5.8 GHz", 0, true, true),
        new("Where I tune", 0),
        new("Wi-Fi channel 6 (2437 MHz)", 2437e6),
        new("Wi-Fi channel 1 (2412 MHz)", 2412e6),
        new("Wi-Fi channel 11 (2462 MHz)", 2462e6),
        new("Wi-Fi channel 149 (5745 MHz)", 5745e6),
        new("DJI 2429.5 MHz + Bluetooth 38", 2429.5e6),
        new("DJI 2444.5 MHz", 2444.5e6),
        new("DJI 2399.5 MHz + Bluetooth 37", 2399.5e6),
        new("DJI 2474.5 MHz + Bluetooth 39", 2474.5e6),
        new("DJI 5756.5 MHz", 5756.5e6),
        new("DJI 5776.5 MHz", 5776.5e6),
        new("DJI 5796.5 MHz", 5796.5e6),
        new("Bluetooth 37 only (2402 MHz)", 2402e6),
    ];

    private readonly ISharpControl _control;
    private readonly SignalEngine _engine;
    private readonly DroneTracker _tracker;
    private readonly Action<bool> _setListening;
    private readonly Action<double> _followRadio;
    private readonly ChannelScanner _scanner;

    private readonly CheckBox _listen = new() { Text = "Listen", AutoSize = true, Appearance = Appearance.Button, FlatStyle = FlatStyle.Flat };
    private readonly ComboBox _where = new() { DropDownStyle = ComboBoxStyle.DropDownList, FlatStyle = FlatStyle.Flat };
    private readonly Button _location = new() { Text = "My location", AutoSize = true, FlatStyle = FlatStyle.Flat };
    private readonly Label _status = new() { AutoSize = false, UseMnemonic = false };
    private readonly SplitContainer _split = new() { Dock = DockStyle.Fill, SplitterWidth = 5 };
    private readonly MapView _map;
    private readonly DroneList _list = new() { Dock = DockStyle.Fill };
    private readonly System.Windows.Forms.Timer _timer = new() { Interval = 250 };
    private readonly ToolTip _tips = new();
    private readonly ContextMenuStrip _locationMenu = new();

    private LocationMode _mode;
    private CancellationTokenSource? _locating;
    private int _selected = -1;
    private long _lastMessages;
    private bool _loaded, _wasPlaying;

    public DronePanel(ISharpControl control, SignalEngine engine, DroneTracker tracker, Action<bool> setListening, Action<double> followRadio)
    {
        _control = control;
        _engine = engine;
        _tracker = tracker;
        _setListening = setListening;
        _followRadio = followRadio;
        _scanner = new ChannelScanner(control, followRadio);
        _scanner.StoppedByUser += () => _where.SelectedIndex = 2;

        Units.Metric = Utils.GetBooleanSetting("droneid.metric", RegionInfo.CurrentRegion.IsMetric);
        _mode = Enum.TryParse(Utils.GetStringSetting("droneid.location", "Auto"), out LocationMode m) && m != LocationMode.Manual ? m : LocationMode.Auto;
        _map = new MapView(Utils.GetStringSetting("droneid.tiles", TileStore.DefaultUrl)) { Dock = DockStyle.Fill };

        SuspendLayout();
        MinimumSize = new Size(220, 260);
        Size = new Size(460, 640);
        _where.Items.AddRange(Choices);
        _where.SelectedIndex = Math.Clamp(Utils.GetIntSetting("droneid.listen", 0), 0, Choices.Length - 1);
        _split.Orientation = Orientation.Horizontal;
        _split.Panel1.Controls.Add(_map);
        _split.Panel2.Controls.Add(_list);
        Controls.Add(_split);
        Controls.Add(_status);
        Controls.Add(_listen);
        Controls.Add(_where);
        Controls.Add(_location);
        _split.Dock = DockStyle.None;
        BuildLocationMenu();
        _tips.SetToolTip(_location, "Your position is rounded to about 1 km, drawn only on this screen, and never saved or shared.");
        _tips.SetToolTip(_listen, "Start or stop decoding drone broadcasts");
        ApplyTheme();
        ResumeLayout();

        _listen.CheckedChanged += (_, _) => { _setListening(_listen.Checked); ApplyChoice(); UpdateStatus(); };
        _where.SelectedIndexChanged += (_, _) => { ApplyChoice(); SaveSettings(); };
        _location.Click += (_, _) => _locationMenu.Show(_location, new Point(0, _location.Height));
        _map.DroneClicked += Select;
        _list.DroneClicked += Select;
        _timer.Tick += (_, _) => Tick();
        _timer.Start();
    }

    protected override void OnLoad(EventArgs e)
    {
        base.OnLoad(e);
        if (_loaded) return;
        _loaded = true;
        Arrange();
        Locate();
    }

    protected override void OnLayout(LayoutEventArgs e)
    {
        base.OnLayout(e);
        if (_loaded) Arrange();
    }

    private void Arrange()
    {
        int gap = LogicalToDeviceUnits(6), w = ClientSize.Width, h = ClientSize.Height;
        if (w < 50 || h < 50) return;
        int row = Math.Max(_listen.PreferredSize.Height, _where.PreferredSize.Height);
        _listen.SetBounds(gap, gap, _listen.PreferredSize.Width, row);
        int locW = _location.PreferredSize.Width;
        bool oneRow = w > _listen.Width + locW + LogicalToDeviceUnits(200) + 4 * gap;
        int x = _listen.Right + gap, y = gap;
        if (oneRow)
        {
            _where.SetBounds(x, y + (row - _where.Height) / 2, Math.Min(LogicalToDeviceUnits(260), w - x - locW - 2 * gap), _where.Height);
            _location.SetBounds(w - gap - locW, y, locW, row);
        }
        else
        {
            _where.SetBounds(x, y + (row - _where.Height) / 2, w - x - gap, _where.Height);
            y += row + gap;
            _location.SetBounds(gap, y, w - 2 * gap, row);
        }
        y += row + gap;
        int statusH = TextRenderer.MeasureText(_status.Text.Length > 0 ? _status.Text : "X", Font, new Size(w - 2 * gap, 1000), TextFormatFlags.WordBreak).Height + 2;
        _status.SetBounds(gap, y, w - 2 * gap, statusH);
        y += statusH + gap;
        _split.SetBounds(0, y, w, Math.Max(60, h - y));

        // Wide window: list beside the map. Narrow sidebar: list below it.
        var want = w > LogicalToDeviceUnits(760) ? Orientation.Vertical : Orientation.Horizontal;
        if (_split.Orientation != want) 
        {
            SetSplitter(_split.Panel1MinSize);           // valid in both directions while turning
            _split.Orientation = want;
            _placed = false;
        }
        if (!_placed && _split.Width > 200 && _split.Height > 150)
        {
            SetSplitter(want == Orientation.Vertical ? (int)(_split.Width * 0.62) : (int)(_split.Height * 0.58));
            _placed = true;
        }
    }
    private bool _placed;

    private void SetSplitter(int distance)
    {
        int total = _split.Orientation == Orientation.Vertical ? _split.Width : _split.Height;
        int max = total - _split.Panel2MinSize - _split.SplitterWidth;
        if (max >= _split.Panel1MinSize) _split.SplitterDistance = Math.Clamp(distance, _split.Panel1MinSize, max);
    }

    private void ApplyTheme()
    {
        Color back = _control.ThemePanelColor, ink = _control.ThemeForeColor;
        if (back.A == 0 || back == Color.Empty) back = _control.ThemeIsDark ? Color.FromArgb(40, 42, 46) : SystemColors.Control;
        // Guard against a theme whose colours are too close to read.
        if (Math.Abs(back.GetBrightness() - ink.GetBrightness()) < 0.35f || ink == Color.Empty) ink = back.GetBrightness() < 0.5f ? Color.White : Color.Black;
        BackColor = back;
        ForeColor = ink;
        var muted = Color.FromArgb((back.R + 2 * ink.R) / 3, (back.G + 2 * ink.G) / 3, (back.B + 2 * ink.B) / 3);
        foreach (Control c in new Control[] { _status, _list, _split, _split.Panel1, _split.Panel2 }) { c.BackColor = back; c.ForeColor = ink; }
        _list.MutedColor = muted;
        var field = _control.ThemeEditorColor;
        if (field.A == 0 || Math.Abs(field.GetBrightness() - ink.GetBrightness()) < 0.35f) field = back;
        foreach (Control c in new Control[] { _listen, _location, _where }) { c.BackColor = field; c.ForeColor = ink; }
        foreach (ButtonBase b in new ButtonBase[] { _listen, _location }) b.FlatAppearance.BorderColor = muted;
        _listen.FlatAppearance.CheckedBackColor = Color.FromArgb(25, 95, 190);
    }

    // ---- listening ----------------------------------------------------------------------------
    private void ApplyChoice()
    {
        _listen.ForeColor = _listen.Checked ? Color.White : ForeColor;
        _listen.Text = _listen.Checked ? "Listening" : "Listen";
        var c = Choices[_where.SelectedIndex];
        if (!_listen.Checked || !c.Scan) _scanner.Stop();
        if (!_listen.Checked) { Arrange(); return; }
        if (c.Scan) _scanner.Start(c.With58);
        else if (c.Hz > 0 && _control.IsPlaying && _control.SourceIsTunable && !TooLowForDrones)
            try { _control.ResetFrequency((long)c.Hz, (long)c.Hz); }
            catch (Exception e) when (e is InvalidOperationException or ArgumentException or ApplicationException) { }
        if (_loaded) Arrange();
    }

    private void Tick()
    {
        bool playing = _control.IsPlaying;
        if (playing && !_wasPlaying) ApplyChoice();          // the radio was started after Listen
        _wasPlaying = playing;
        if (playing) _followRadio(Choices[_where.SelectedIndex].Hz);
        double rate = _control.IsPlaying ? _engine.SampleRate : 0;
        if (rate > 0 && !TooLowForDrones) _scanner.Tick(rate);
        var drones = _tracker.Snapshot(DateTime.UtcNow, ForgetAfter);
        long messages = drones.Sum(d => (long)d.Messages);
        if (messages > _lastMessages) _scanner.DroneHeard();
        _lastMessages = messages;
        if (_selected != -1 && drones.All(d => d.Number != _selected)) _selected = -1;
        UpdateStatus();
        _map.SetDrones(drones, _selected);
        _list.SetDrones(drones, _selected);
    }

    private void Select(int number)
    {
        _selected = number;
        var d = _tracker.Snapshot(DateTime.UtcNow, ForgetAfter).FirstOrDefault(t => t.Number == number);
        if (d != null) _map.Focus(d);
        Tick();
    }

    private void UpdateStatus()
    {
        string text = StatusText(out string empty);
        _list.EmptyText = empty;
        if (_status.Text == text) return;
        _status.Text = text;
        if (_loaded) Arrange();
    }

    private string StatusText(out string empty)
    {
        empty = "";
        if (!_listen.Checked)
        {
            empty = "Press Listen to start. A scan or a chosen channel retunes SDR#.";
            return "Not listening.";
        }
        if (!_control.IsPlaying) { empty = "Drones appear here when their broadcasts are received."; return "Start the radio in SDR# to begin."; }
        double rate = _engine.SampleRate, center = _engine.CenterHz;
        const string reach = "This radio ends near 1.8 GHz, but drones transmit at 2.4 and 5.8 GHz. You need a HackRF or similar, or a downconverter.";
        if (TooLowForDrones) { empty = reach; return reach; }
        if (rate <= 0) return "Waiting for samples from the radio…";
        if (rate < 1.9e6)
            return $"Sample rate is {rate / 1e6:0.###} MSPS. Bluetooth Remote ID needs at least 2, and DJI drones need 20.";
        if (_scanner.Problem != null)
            return _scanner.Problem;
        var st = _engine.GetStatus();
        string at = $"{center / 1e6:0.0} MHz, {rate / 1e6:0.#} MSPS";
        if (st.Count == 0)
            return $"{at}: no drone channel fits here. Choose a channel or a scan above.";
        string heard = HeardText(rate);
        string error = st.Select(s => s.Error).FirstOrDefault(e => e != null) is string x ? $"\nA decoder stopped: {x}" : "";
        string slow = st.Max(s => s.DropRatio) > 0.05 ? "\nThis PC can't keep up. Close other plugins or choose a single channel." : "";
        string limit = rate < 9.9e6 ? "\nBluetooth only at this sample rate. DJI drones need 20 MSPS." : rate < 19.9e6 ? "\nSet 20 MSPS to also receive Wi-Fi g beacons." : "";
        empty = "No drones heard yet. The counters above also count ordinary Wi-Fi and Bluetooth devices, so if they rise, reception works.";
        return $"{(_scanner.Active ? "Scanning, now " : "")}{at}\nFrames heard:  {heard}{limit}{slow}{error}";
    }

    /// <summary>These radios end near 1.8 GHz. A frequency shift in SDR# means a downconverter is in use.</summary>
    private bool TooLowForDrones => _control.SourceIsTunable && !_control.FrequencyShiftEnabled && _control.SourceName is string s
        && (s.Contains("RTL", StringComparison.OrdinalIgnoreCase) || s.Contains("AIRSPY", StringComparison.OrdinalIgnoreCase));

    private string HeardText(double rate)
    {
        string text = $"Bluetooth {_engine.Heard(SignalKind.Bluetooth):#,0}";
        return rate < 9.9e6 ? text
            : $"Wi-Fi {_engine.Heard(SignalKind.WifiOfdm) + _engine.Heard(SignalKind.WifiDsss):#,0}  ·  DJI {_engine.Heard(SignalKind.Dji):#,0}  ·  {text}";
    }

    // ---- own location -------------------------------------------------------------------------
    private void BuildLocationMenu()
    {
        void Add(string text, LocationMode mode) => _locationMenu.Items.Add(new ToolStripMenuItem(text, null, (_, _) => { _mode = mode; SaveSettings(); Locate(); }) { Tag = mode });
        Add("Automatic (GPS / Windows location, then IP address)", LocationMode.Auto);
        Add("GPS / Windows location only", LocationMode.Windows);
        Add("IP address only", LocationMode.Ip);
        Add("Click it on the map", LocationMode.Manual);
        Add("Off", LocationMode.Off);
        _locationMenu.Items.Add(new ToolStripSeparator());
        var metric = new ToolStripMenuItem("Show metres and km/h") { CheckOnClick = true, Checked = Units.Metric };
        metric.CheckedChanged += (_, _) => { Units.Metric = metric.Checked; SaveSettings(); Tick(); };
        _locationMenu.Items.Add(metric);
        _locationMenu.Opening += (_, _) =>
        {
            foreach (var i in _locationMenu.Items.OfType<ToolStripMenuItem>()) if (i.Tag is LocationMode m) i.Checked = m == _mode;
        };
    }

    private async void Locate()
    {
        _locating?.Cancel();
        var cancel = (_locating = new CancellationTokenSource()).Token;
        _map.PickPosition = null;
        if (_mode == LocationMode.Off) { _map.SetUserPosition(null); _location.Text = "My location: off"; Arrange(); return; }
        if (_mode == LocationMode.Manual)
        {
            _location.Text = "My location: click map";
            _map.PickPosition = (lat, lon) => { _map.SetUserPosition(new RoughPosition(lat, lon, 1200, "map")); _location.Text = "My location: set by you"; Arrange(); };
            _map.Invalidate();
            Arrange();
            return;
        }
        _location.Text = "My location: finding…";
        Arrange();
        try
        {
            var p = await UserLocator.LocateAsync(_mode, cancel);
            if (cancel.IsCancellationRequested || IsDisposed) return;
            _map.SetUserPosition(p);
            _location.Text = p == null ? "My location: not found" : $"My location: {p.Source}";
        }
        catch (OperationCanceledException) { return; }
        catch (Exception) when (!IsDisposed) { _location.Text = "My location: not found"; }
        Arrange();
    }

    public void SaveSettings()
    {
        // The chosen method is saved. The position itself never is.
        Utils.SaveSetting("droneid.listen", _where.SelectedIndex.ToString(CultureInfo.InvariantCulture));
        Utils.SaveSetting("droneid.location", _mode.ToString());
        Utils.SaveSetting("droneid.metric", Units.Metric.ToString());
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing)
        {
            _timer.Dispose();
            _locating?.Cancel();
            _tips.Dispose();
            _locationMenu.Dispose();
        }
        base.Dispose(disposing);
    }
}
