using System;
using System.Collections.Generic;
using System.IO;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// Turns serial numbers and DJI product codes into model names.
/// Extra serial prefixes can be added in drone-models.csv next to the plugin DLL.
/// </summary>
public static class DroneModels
{
    // First 8 characters of the Remote ID serial, from FAA declarations of compliance.
    private static readonly Dictionary<string, string> Prefixes = new(StringComparer.OrdinalIgnoreCase)
    {
        ["1581F6MK"] = "DJI Mavic 3 Pro Cine", ["1581F67Q"] = "DJI Mavic 3 Pro", ["1581F4Z4"] = "DJI Inspire 3",
        ["1581F08Q"] = "DJI Mavic Pro Platinum", ["1581F5YH"] = "DJI Mini 3", ["1581F5FK"] = "DJI Mavic 3 Multispectral",
        ["1581F67P"] = "DJI Mavic 3 Classic", ["1581F574"] = "DJI Agras T40", ["1581F446"] = "DJI Agras T30",
        ["1581F1ZN"] = "DJI Matrice 300 RTK", ["1581F5FJ"] = "DJI Mavic 3 Thermal", ["1581F5FH"] = "DJI Mavic 3 Enterprise",
        ["1581F5BK"] = "DJI Matrice 30T", ["1581F4BN"] = "DJI Matrice 30", ["1581F4QZ"] = "DJI Mavic 3 Cine",
        ["1581F45T"] = "DJI Mavic 3", ["1581F4QW"] = "DJI Avata", ["1581F3YT"] = "DJI Air 2S",
        ["1581F4XF"] = "DJI Mini 3 Pro", ["1581F6N8"] = "DJI Air 3 (probably)",
    };

    private static readonly Dictionary<string, string> Makers = new(StringComparer.OrdinalIgnoreCase)
    {
        ["1581"] = "DJI", ["1748"] = "Autel", ["1588"] = "Parrot", ["1668"] = "Skydio",
    };

    // Product codes carried in DJI's own DroneID frames.
    private static readonly Dictionary<int, string> DjiCodes = new()
    {
        [1] = "Inspire 1", [2] = "Phantom 3", [3] = "Phantom 3", [4] = "Phantom 3 Standard", [5] = "Matrice 100",
        [10] = "A3 flight controller", [11] = "Phantom 4", [12] = "Agras MG-1", [14] = "Matrice 600", [15] = "Phantom 3 4K",
        [16] = "Mavic Pro", [17] = "Inspire 2", [18] = "Phantom 4 Pro", [20] = "N3 flight controller", [21] = "Spark",
        [23] = "Matrice 600 Pro", [24] = "Mavic Air", [25] = "Matrice 200", [26] = "Phantom 4 series", [27] = "Phantom 4 Advanced",
        [28] = "Matrice 210", [30] = "Matrice 210 RTK", [35] = "Phantom 4 RTK", [36] = "Phantom 4 Pro V2",
        [38] = "Agras MG-1P", [40] = "Agras MG-1P RTK", [41] = "Mavic 2", [44] = "Matrice 200 V2",
        [51] = "Mavic 2 Enterprise", [53] = "Mavic Mini", [58] = "Mavic Air 2", [59] = "Phantom 4 Multispectral",
        [60] = "Matrice 300 RTK", [61] = "FPV", [63] = "Mini 2", [64] = "Agras T10", [65] = "Agras T30", [66] = "Air 2S",
        [67] = "Matrice 30", [68] = "Mavic 3", [69] = "Mavic 2 Enterprise Advanced", [70] = "Mini SE",
    };

    public static void LoadExtra(string path)
    {
        try
        {
            if (!File.Exists(path)) return;
            foreach (var line in File.ReadLines(path))
            {
                if (line.StartsWith('#')) continue;
                int c = line.IndexOf(',');
                if (c >= 4) lock (Prefixes) Prefixes[line[..c].Trim()] = line[(c + 1)..].Trim();
            }
        }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
    }

    public static string? FromSerial(string serial)
    {
        lock (Prefixes)
            for (int n = Math.Min(serial.Length, 12); n >= 5; n--)
                if (Prefixes.TryGetValue(serial[..n], out var model)) return model;
        if (serial.Length < 5) return null;
        if (Makers.TryGetValue(serial[..4], out var maker))
            return maker == "DJI" && serial.Length >= 8 ? $"DJI (model code {serial.Substring(5, 3)})" : maker;
        return serial.Length == 20 ? $"Maker code {serial[..4]}" : null;
    }

    public static string FromDjiCode(int code) =>
        DjiCodes.TryGetValue(code, out var n) ? "DJI " + n : $"DJI (product code {code})";
}
