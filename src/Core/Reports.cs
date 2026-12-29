using System;

namespace SDRSharp.DroneId.Core;

/// <summary>One decoded update about one aircraft. Unknown values are null.</summary>
public sealed class DroneReport
{
    public DateTime TimeUtc = DateTime.UtcNow;
    public string Source = "";
    /// <summary>Identifies the transmitter (radio address), used until a serial number is known.</summary>
    public string TransmitterKey = "";
    public string? Serial;
    public string? Model;
    public string? AircraftType;
    public double? Latitude, Longitude;
    public double? AltitudeM;
    public string AltitudeReference = "";
    public double? HeightM;
    public double? TrackDeg, SpeedMps, VerticalMps;
    public bool? Airborne;
    public double FrequencyHz;
    public float SignalDbfs;
    public float SnrDb;
    public string? Note;

    public bool HasPosition => Latitude is double la && Longitude is double lo
        && Math.Abs(la) <= 90 && Math.Abs(lo) <= 180 && !(la == 0 && lo == 0);
}

public interface IDecoder
{
    string Name { get; }
    /// <summary>Valid frames of the right radio type, from any device. Shows that reception works.</summary>
    long FramesHeard { get; }
    void Process(float[] re, float[] im, int count);
}
