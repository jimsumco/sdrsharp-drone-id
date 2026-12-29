using System;
using System.Collections.Generic;
using SDRSharp.Common;
using SDRSharp.DroneId.Core;

namespace SDRSharp.DroneId;

/// <summary>
/// Steps SDR# through the drone channels. It stops as soon as the user tunes by hand,
/// and stays longer on a channel where a drone was just heard.
/// </summary>
public sealed class ChannelScanner
{
    private readonly ISharpControl _control;
    private readonly Action<double> _followRadio;
    private List<double> _centers = new();
    private double _rate;
    private bool _include58;
    private int _index = -1;
    private long _expected;
    private DateTime _arrived, _lastHeard;

    public bool Active { get; private set; }
    public string? Problem { get; private set; }
    public event Action? StoppedByUser;

    public ChannelScanner(ISharpControl control, Action<double> followRadio)
    {
        _control = control;
        _followRadio = followRadio;
    }

    public void Start(bool include58) { Active = true; _include58 = include58; _rate = 0; _index = -1; _expected = 0; Problem = null; }
    public void Stop() { Active = false; Problem = null; }

    /// <summary>Called when a drone was received on the current channel.</summary>
    public void DroneHeard() => _lastHeard = DateTime.UtcNow;

    /// <summary>Call about four times a second on the UI thread.</summary>
    public void Tick(double sampleRate)
    {
        if (!Active || !_control.IsPlaying) { _expected = 0; return; }
        if (!_control.SourceIsTunable) { Problem = "This source can't be tuned, so there is nothing to scan."; return; }
        var now = DateTime.UtcNow;
        if (sampleRate != _rate)
        {
            _rate = sampleRate;
            _centers = ScanPlan.Centers(sampleRate, _include58);
            _index = -1;
            _expected = 0;
        }
        if (_centers.Count == 0) return;

        if (_expected != 0 && Math.Abs(_control.CenterFrequency - _expected) > 20000)
        {
            Active = false;
            StoppedByUser?.Invoke();
            return;
        }
        if (_expected != 0)
        {
            var here = now - _arrived;
            // DJI repeats every 0.64 s and Remote ID every second, so two seconds catches either.
            if (here < TimeSpan.FromSeconds(2.2)) return;
            if (now - _lastHeard < TimeSpan.FromSeconds(2.5) && here < TimeSpan.FromSeconds(12)) return;
            if (_centers.Count == 1) return;
        }
        _index = (_index + 1) % _centers.Count;
        long hz = (long)_centers[_index];
        try
        {
            _control.ResetFrequency(hz, hz);
            _followRadio(0);
            // Remember what the radio actually settled on.
            _expected = _control.CenterFrequency;
            Problem = Math.Abs(_expected - hz) > 200000 ? $"This radio can't tune to {hz / 1e6:0.0} MHz." : null;
        }
        catch (Exception e) when (e is InvalidOperationException or ArgumentException or ApplicationException)
        {
            Problem = $"This radio can't tune to {hz / 1e6:0.0} MHz.";
            _expected = _control.CenterFrequency;
        }
        _arrived = now;
    }
}
