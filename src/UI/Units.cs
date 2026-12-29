using System;

namespace SDRSharp.DroneId.UI;

public static class Units
{
    public static bool Metric;

    public static string Length(double? m) => m == null ? "–" : Metric ? $"{m:#,0} m" : $"{m * 3.28084:#,0} ft";
    public static string Speed(double? mps) => mps == null ? "–" : Metric ? $"{mps * 3.6:0} km/h" : $"{mps * 2.23694:0} mph";
    private static readonly string[] Points = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    public static string Direction(double deg) => $"{Points[(int)Math.Round(deg / 45) % 8]} ({deg:0}°)";
    public static string Age(TimeSpan t) => t.TotalSeconds < 2 ? "now" : t.TotalSeconds < 60 ? $"{t.TotalSeconds:0} s ago" : $"{t.TotalMinutes:0} min ago";
}
