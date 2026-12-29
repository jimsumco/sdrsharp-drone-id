using System;
using System.IO;
using System.Windows.Forms;
using SDRSharp.Common;
using SDRSharp.DroneId.Core;
using SDRSharp.DroneId.UI;
using SDRSharp.Radio;

namespace SDRSharp.DroneId;

public sealed unsafe class DroneIdPlugin : ISharpPlugin, ICanLazyLoadGui, ISupportStatus, IExtendedNameProvider, IIQProcessor
{
    private readonly SignalEngine _engine = new();
    private readonly DroneTracker _tracker = new();
    private ISharpControl _control = null!;
    private DronePanel? _gui;
    private bool _hooked;

    public string DisplayName => "Drone ID";
    public string Category => "Decoders";
    public string MenuItemName => DisplayName;
    public bool IsActive => _gui is { IsDisposed: false, Visible: true };

    public UserControl Gui
    {
        get { LoadGui(); return _gui!; }
    }

    public void LoadGui()
    {
        if (_gui == null || _gui.IsDisposed) _gui = new DronePanel(_control, _engine, _tracker, SetListening, FollowRadio);
    }

    public void Initialize(ISharpControl control)
    {
        _control = control;
        DroneModels.LoadExtra(Path.Combine(Path.GetDirectoryName(typeof(DroneIdPlugin).Assembly.Location) ?? ".", "drone-models.csv"));
        _engine.Report += _tracker.Update;
    }

    public void Close()
    {
        SetListening(false);
        _gui?.SaveSettings();
        _engine.Dispose();
    }

    private void SetListening(bool on)
    {
        Enabled = on;
        if (on && !_hooked) { _control.RegisterStreamHook(this, ProcessorType.RawIQ); _hooked = true; }
        else if (!on && _hooked) { _control.UnregisterStreamHook(this); _hooked = false; }
    }

    /// <summary>Points the decoders at the current tuning. Runs on the UI thread.</summary>
    /// <param name="recordedAt">Channel chosen by the user, used for recordings that don't state their frequency.</param>
    private void FollowRadio(double recordedAt)
    {
        double rate = _sampleRate, center = _control.CenterFrequency;
        if (rate <= 0 || !_hooked) return;
        if (recordedAt > 0 && !_control.SourceIsTunable && ScanPlan.Receivable(center, rate).Count == 0) center = recordedAt;
        _engine.Configure(center, rate);
    }

    // ---- IIQProcessor: called by SDR# on its radio thread ----
    private double _sampleRate;
    public bool Enabled { get; set; }
    public double SampleRate { set => _sampleRate = value; }

    public void Process(SDRSharp.Radio.Complex* buffer, int length)
    {
        // Only a copy happens here. Decoding runs on the engine's own threads.
        _engine.Submit((float*)buffer, length);
    }
}
