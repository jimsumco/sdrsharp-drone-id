using System;
using System.Collections.Generic;
using System.Linq;

namespace SDRSharp.DroneId.Core;

/// <summary>Everything currently known about one aircraft.</summary>
public sealed class DroneTrack
{
    public required int Number { get; init; }
    public string? Serial, Model, AircraftType, Note;
    public string Source = "";
    public DateTime FirstUtc, LastUtc;
    public double? Latitude, Longitude, AltitudeM, HeightM, TrackDeg, SpeedMps, VerticalMps;
    public string AltitudeReference = "";
    public bool? Airborne;
    public float SignalDbfs, SnrDb;
    public double FrequencyHz;
    public int Messages;
    public List<(double Lat, double Lon)> Trail = new();

    public string Title => Model ?? AircraftType ?? "Unidentified drone";
    public DroneTrack Copy()
    {
        var c = (DroneTrack)MemberwiseClone();
        c.Trail = new(Trail);
        return c;
    }
}

public sealed class DroneTracker
{
    private const int MaxTrail = 600;
    private readonly object _sync = new();
    private readonly Dictionary<string, DroneTrack> _byKey = new();
    private int _next = 1;

    /// <summary>
    /// DroneID uses DJI's 14-character serial; for older models Remote ID wraps that same serial as
    /// 1581F + serial + 0. Filing a track under both forms puts both broadcasts on one aircraft.
    /// </summary>
    private static IEnumerable<string> SerialKeys(string s)
    {
        yield return "S" + s;
        if (s.Length == 20 && s.StartsWith("1581F", StringComparison.Ordinal)) yield return "S" + s.Substring(5, 14);
    }

    public void Update(DroneReport r)
    {
        lock (_sync)
        {
            var serialKeys = r.Serial != null ? SerialKeys(r.Serial).ToArray() : [];
            _byKey.TryGetValue(r.TransmitterKey, out var t);
            var known = serialKeys.Select(k => _byKey.GetValueOrDefault(k)).FirstOrDefault(x => x != null);
            if (known != null && known != t)
            {
                if (t != null && t.Serial == null) Absorb(known, t);
                t = known;
            }
            else if (known == null && t?.Serial != null && serialKeys.Length > 0)
                t = null;                                   // same radio address, different aircraft
            t ??= new DroneTrack { Number = _next++, FirstUtc = r.TimeUtc };
            _byKey[r.TransmitterKey] = t;
            foreach (var k in serialKeys) _byKey[k] = t;

            t.LastUtc = r.TimeUtc;
            t.Messages++;
            // Prefer the full Remote ID serial over DJI's short form.
            if (r.Serial != null && (t.Serial == null || r.Serial.Length > t.Serial.Length)) t.Serial = r.Serial;
            // A generic name from a partial frame never replaces a real model name.
            if (r.Model != null && (t.Model == null || IsGeneric(t.Model) || !IsGeneric(r.Model))) t.Model = r.Model;
            t.AircraftType ??= r.AircraftType;
            t.Source = r.Source;
            t.SignalDbfs = r.SignalDbfs;
            t.SnrDb = r.SnrDb;
            t.FrequencyHz = r.FrequencyHz;
            t.Note = r.Note ?? t.Note;
            t.Airborne = r.Airborne ?? t.Airborne;
            if (r.AltitudeM != null) { t.AltitudeM = r.AltitudeM; t.AltitudeReference = r.AltitudeReference; }
            t.HeightM = r.HeightM ?? t.HeightM;
            t.VerticalMps = r.VerticalMps ?? t.VerticalMps;
            if (r.SpeedMps != null) { t.SpeedMps = r.SpeedMps; t.TrackDeg = r.TrackDeg; }
            if (r.HasPosition)
            {
                t.Latitude = r.Latitude;
                t.Longitude = r.Longitude;
                var p = (r.Latitude!.Value, r.Longitude!.Value);
                if (t.Trail.Count == 0 || t.Trail[^1] != p) t.Trail.Add(p);
                if (t.Trail.Count > MaxTrail) t.Trail.RemoveRange(0, t.Trail.Count - MaxTrail);
            }
        }
    }

    private static bool IsGeneric(string model) => model == "DJI drone" || model.Contains("code ", StringComparison.Ordinal);

    private void Absorb(DroneTrack into, DroneTrack from)
    {
        foreach (var k in _byKey.Where(p => p.Value == from).Select(p => p.Key).ToList()) _byKey[k] = into;
        into.Messages += from.Messages;
        if (from.FirstUtc < into.FirstUtc) into.FirstUtc = from.FirstUtc;
    }

    public List<DroneTrack> Snapshot(DateTime nowUtc, TimeSpan forgetAfter)
    {
        lock (_sync)
        {
            foreach (var k in _byKey.Where(p => nowUtc - p.Value.LastUtc > forgetAfter).Select(p => p.Key).ToList()) _byKey.Remove(k);
            return _byKey.Values.Distinct().OrderBy(t => t.Number).Select(t => t.Copy()).ToList();
        }
    }

    public void Clear() { lock (_sync) _byKey.Clear(); }
}
