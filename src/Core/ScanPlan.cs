using System;
using System.Collections.Generic;
using System.Linq;

namespace SDRSharp.DroneId.Core;

public enum SignalKind { WifiOfdm, WifiDsss, Dji, Bluetooth }

/// <summary>One radio channel that can carry drone identification.</summary>
public sealed record Target(SignalKind Kind, double Hz, int Channel)
{
    public double MinRate => Kind switch
    {
        SignalKind.WifiOfdm => 19.9e6, SignalKind.WifiDsss => 9.9e6, SignalKind.Dji => 9.9e6, _ => 1.9e6
    };

    // Distance from the channel centre that has to fit inside the receiver's bandwidth.
    private double HalfWidth => Kind switch
    {
        SignalKind.WifiOfdm => 8.4e6, SignalKind.WifiDsss => 4.9e6, SignalKind.Dji => 4.55e6, _ => 0.6e6
    };

    public bool Fits(double centerHz, double rate) =>
        rate >= MinRate && Math.Abs(Hz - centerHz) + HalfWidth <= rate * 0.495;

    public IDecoder CreateDecoder(double rate, double centerHz, Action<DroneReport> output) => Kind switch
    {
        SignalKind.WifiOfdm => new WifiOfdmDecoder(rate, centerHz, Hz, output),
        SignalKind.WifiDsss => new WifiDsssDecoder(rate, centerHz, Hz, output),
        SignalKind.Dji => new DjiDecoder(rate, centerHz, Hz, output),
        _ => new BleDecoder(rate, centerHz, Channel, Hz, output)
    };
}

public static class ScanPlan
{
    public static double WifiHz(int channel) => channel <= 13 ? (2407 + 5 * channel) * 1e6 : (5000 + 5 * channel) * 1e6;

    private static readonly Target[] All = Build();

    private static Target[] Build()
    {
        var t = new List<Target>();
        // Order matters: the scanner visits the most useful channels first.
        foreach (int ch in (int[])[6, 1, 11]) { t.Add(new(SignalKind.WifiOfdm, WifiHz(ch), ch)); t.Add(new(SignalKind.WifiDsss, WifiHz(ch), ch)); }
        foreach (double hz in DjiDecoder.Channels24) t.Add(new(SignalKind.Dji, hz, 0));
        foreach (var (ch, hz) in BleDecoder.Channels) t.Add(new(SignalKind.Bluetooth, hz, ch));
        foreach (int ch in (int[])[149, 157, 161, 165, 153]) t.Add(new(SignalKind.WifiOfdm, WifiHz(ch), ch));
        foreach (double hz in DjiDecoder.Channels58) t.Add(new(SignalKind.Dji, hz, 0));
        return t.ToArray();
    }

    /// <summary>Everything that can be received with this tuning.</summary>
    public static List<Target> Receivable(double centerHz, double rate)
    {
        var list = All.Where(t => t.Fits(centerHz, rate)).ToList();
        // When tuned exactly to another Wi-Fi channel, listen there as well.
        foreach (int ch in Enumerable.Range(1, 13).Concat([36, 40, 44, 48, 149, 153, 157, 161, 165]))
        {
            if (Math.Abs(WifiHz(ch) - centerHz) > 1e6 || list.Any(t => t.Kind != SignalKind.Dji && t.Hz == WifiHz(ch))) continue;
            list.Add(new(SignalKind.WifiOfdm, WifiHz(ch), ch));
            if (ch <= 13) list.Add(new(SignalKind.WifiDsss, WifiHz(ch), ch));
            list.RemoveAll(t => !t.Fits(centerHz, rate));
            break;
        }
        return list;
    }

    /// <summary>A short list of centre frequencies that together cover all receivable channels.</summary>
    public static List<double> Centers(double rate, bool include58)
    {
        var centers = new List<double>();
        foreach (var t in All)
        {
            if (t.Hz > 5e9 && !include58) continue;
            if (rate < t.MinRate || centers.Any(c => t.Fits(c, rate))) continue;
            centers.Add(t.Hz);
        }
        return centers;
    }
}
