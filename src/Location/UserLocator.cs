using System;
using System.Net.Http;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;

namespace SDRSharp.DroneId.Location;

public enum LocationMode { Auto, Windows, Ip, Manual, Off }

/// <summary>
/// The user's own rough position. It exists only in memory: it is never saved, logged,
/// exported or sent, and it is rounded before anything else sees it.
/// </summary>
public sealed class RoughPosition
{
    public double Latitude { get; }
    public double Longitude { get; }
    public double RadiusM { get; }
    public string Source { get; }

    public RoughPosition(double lat, double lon, double accuracyM, string source)
    {
        // 0.01 degree is about 1.1 km, so the exact spot is gone from here on.
        Latitude = Math.Round(lat, 2);
        Longitude = Math.Round(lon, 2);
        RadiusM = Math.Clamp(accuracyM, 1200, 50000);
        Source = source;
    }

    // Keeps coordinates out of logs and error reports.
    public override string ToString() => "(hidden)";
}

public static class UserLocator
{
    private static readonly HttpClient Http = new() { Timeout = TimeSpan.FromSeconds(10) };
    private static readonly string[] IpServices = ["https://free.freeipapi.com/api/v1/json", "https://ipwho.is/"];

    public static async Task<RoughPosition?> LocateAsync(LocationMode mode, CancellationToken cancel)
    {
        if (mode is LocationMode.Auto or LocationMode.Windows)
        {
            var w = await WindowsLocation.ReadAsync(TimeSpan.FromSeconds(12), cancel).ConfigureAwait(false);
            if (w is var (lat, lon, radius)) return new RoughPosition(lat, lon, radius, "Windows location");
        }
        if (mode is LocationMode.Auto or LocationMode.Ip)
            foreach (var url in IpServices)
                try
                {
                    var p = ParseIpReply(await Http.GetStringAsync(url, cancel).ConfigureAwait(false));
                    if (p != null) return p;
                }
                catch (HttpRequestException) { }
                catch (JsonException) { }
                catch (TaskCanceledException) when (!cancel.IsCancellationRequested) { }
        return null;
    }

    public static RoughPosition? ParseIpReply(string json)
    {
        using var doc = JsonDocument.Parse(json);
        var o = doc.RootElement;
        if (o.ValueKind != JsonValueKind.Object) return null;
        if (o.TryGetProperty("latitude", out var a) && o.TryGetProperty("longitude", out var b)
            && a.ValueKind == JsonValueKind.Number && b.ValueKind == JsonValueKind.Number
            && !(a.GetDouble() == 0 && b.GetDouble() == 0))
            return new RoughPosition(a.GetDouble(), b.GetDouble(), 25000, "IP address");
        return null;
    }
}
