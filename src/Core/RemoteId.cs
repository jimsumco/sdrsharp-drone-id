using System;
using System.Buffers.Binary;
using System.Text;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// Parses ASTM F3411 / ASD-STAN EN 4709-002 broadcast Remote ID messages.
/// The pilot's position (System message) is deliberately skipped: it is never read, shown or stored.
/// </summary>
public static class RemoteId
{
    public const int MessageSize = 25;

    /// <summary>Parses one message or a message pack into the report. Returns false if nothing was understood.</summary>
    public static bool Parse(ReadOnlySpan<byte> msg, DroneReport r)
    {
        if (msg.Length < 1) return false;
        int type = msg[0] >> 4;
        if (type == 0xF)
        {
            if (msg.Length < 3 || msg[1] != MessageSize) return false;
            int n = msg[2];
            if (n is < 1 or > 9 || msg.Length < 3 + n * MessageSize) return false;
            bool any = false;
            for (int i = 0; i < n; i++)
            {
                var m = msg.Slice(3 + i * MessageSize, MessageSize);
                if (m[0] >> 4 != 0xF) any |= Parse(m, r);
            }
            return any;
        }
        if (msg.Length < MessageSize) return false;
        switch (type)
        {
            case 0: return ParseBasicId(msg, r);
            case 1: return ParseLocation(msg, r);
            case 3:
                // Self-ID is free text set by the operator; it is not needed for any displayed field.
                return true;
            case 2: case 4: case 5: return true;
            default: return false;
        }
    }

    private static bool ParseBasicId(ReadOnlySpan<byte> m, DroneReport r)
    {
        int idType = m[1] >> 4, ua = m[1] & 0xF;
        r.AircraftType ??= UaTypeName(ua);
        if (idType is < 1 or > 4) return true;
        string id = idType is 1 or 2 ? Ascii(m.Slice(2, 20)) : Convert.ToHexString(m.Slice(2, 20)).TrimEnd('0');
        if (id.Length == 0) return true;
        // The manufacturer serial wins over a registration or session ID in the same pack.
        if (idType == 1 || r.Serial == null) r.Serial = id;
        if (idType == 1) r.Model = DroneModels.FromSerial(id);
        return true;
    }

    private static bool ParseLocation(ReadOnlySpan<byte> m, DroneReport r)
    {
        int status = m[1] >> 4;
        bool heightAgl = (m[1] & 4) != 0, west = (m[1] & 2) != 0, fast = (m[1] & 1) != 0;
        r.Airborne = status switch { 1 => false, 2 or 3 => true, _ => null };

        int track = m[2] + (west ? 180 : 0);
        double speed = fast ? m[3] * 0.75 + 255 * 0.25 : m[3] * 0.25;
        bool speedKnown = !(fast && m[3] == 255);
        if (speedKnown) r.SpeedMps = speed;
        // 361 means "unknown". A hovering aircraft has no meaningful direction either.
        if (track <= 360 && speedKnown && speed >= 0.5) r.TrackDeg = track % 360;
        double v = (sbyte)m[4] * 0.5;
        if (Math.Abs(v) <= 62) r.VerticalMps = v;

        double lat = BinaryPrimitives.ReadInt32LittleEndian(m[5..]) * 1e-7;
        double lon = BinaryPrimitives.ReadInt32LittleEndian(m[9..]) * 1e-7;
        if (Math.Abs(lat) <= 90 && Math.Abs(lon) <= 180 && !(lat == 0 && lon == 0))
        {
            r.Latitude = lat;
            r.Longitude = lon;
        }
        double? pressure = Altitude(m[13..]), geodetic = Altitude(m[15..]), height = Altitude(m[17..]);
        r.AltitudeM = geodetic ?? pressure;
        r.AltitudeReference = geodetic != null ? "GPS" : pressure != null ? "pressure" : "";
        // Height is relative to take-off unless the flag says ground level; only label what is known.
        r.HeightM = height;
        if (heightAgl && height != null) r.Note = "Height is above ground level.";
        return true;
    }

    private static double? Altitude(ReadOnlySpan<byte> b)
    {
        double v = BinaryPrimitives.ReadUInt16LittleEndian(b) * 0.5 - 1000;
        return v <= -1000 ? null : v;
    }

    internal static string Ascii(ReadOnlySpan<byte> b)
    {
        var sb = new StringBuilder(b.Length);
        foreach (byte c in b)
        {
            if (c == 0) break;
            if (c is > 32 and < 127) sb.Append((char)c);
        }
        return sb.ToString();
    }

    public static string? UaTypeName(int t) => t switch
    {
        1 => "Airplane", 2 => "Multirotor", 3 => "Gyroplane", 4 => "VTOL hybrid", 5 => "Ornithopter",
        6 => "Glider", 7 => "Kite", 8 => "Free balloon", 9 => "Captive balloon", 10 => "Airship",
        11 => "Parachute", 12 => "Rocket", 13 => "Tethered aircraft", 14 => "Ground obstacle", 15 => "Other",
        _ => null
    };
}

/// <summary>Finds Remote ID payloads inside 802.11 management frames.</summary>
public static class WifiRemoteId
{
    private static ReadOnlySpan<byte> AstmOui => [0xFA, 0x0B, 0xBC];
    private static ReadOnlySpan<byte> NanServiceId => [0x88, 0x69, 0x19, 0x9D, 0x92, 0x09];

    /// <summary>True for frame types that can carry Remote ID (beacon, probe response, action).</summary>
    public static bool IsCandidate(byte frameControl0) => frameControl0 is 0x80 or 0x50 or 0xD0;

    /// <param name="frame">Complete MPDU without the FCS.</param>
    public static DroneReport? Parse(ReadOnlySpan<byte> frame)
    {
        if (frame.Length < 26 || !IsCandidate(frame[0])) return null;
        string mac = Convert.ToHexString(frame.Slice(10, 6));
        return frame[0] == 0xD0 ? ParseNan(frame[24..], mac) : ParseBeacon(frame[24..], mac);
    }

    private static DroneReport? ParseBeacon(ReadOnlySpan<byte> body, string mac)
    {
        if (body.Length < 12) return null;
        var r = new DroneReport { Source = "Remote ID, Wi-Fi beacon", TransmitterKey = "W" + mac };
        bool found = false;
        string? ssidSerial = null;
        for (int i = 12; i + 2 <= body.Length;)
        {
            int id = body[i], len = body[i + 1];
            if (i + 2 + len > body.Length) break;
            var ie = body.Slice(i + 2, len);
            if (id == 0)
            {
                string ssid = RemoteId.Ascii(ie);
                if (ssid.StartsWith("RID-", StringComparison.Ordinal) && ssid.Length is >= 14 and <= 24) ssidSerial = ssid[4..];
            }
            else if (id == 221 && len > 5 && ie[..3].SequenceEqual(AstmOui) && ie[3] == 0x0D)
                found |= RemoteId.Parse(ie[5..], r);
            i += 2 + len;
        }
        if (!found) return null;
        if (r.Serial == null && ssidSerial != null)
        {
            r.Serial = ssidSerial;
            r.Model = DroneModels.FromSerial(ssidSerial);
        }
        return r;
    }

    private static DroneReport? ParseNan(ReadOnlySpan<byte> b, string mac)
    {
        // Public action, vendor specific, Wi-Fi Alliance OUI, NAN service discovery.
        if (b.Length < 6 || b[0] != 0x04 || b[1] != 0x09 || b[2] != 0x50 || b[3] != 0x6F || b[4] != 0x9A || b[5] != 0x13) return null;
        for (int i = 6; i + 3 <= b.Length;)
        {
            int id = b[i], len = BinaryPrimitives.ReadUInt16LittleEndian(b[(i + 1)..]);
            if (i + 3 + len > b.Length) break;
            var a = b.Slice(i + 3, len);
            if (id == 0x03 && a.Length >= 10 && a[..6].SequenceEqual(NanServiceId))
            {
                int control = a[8], p = 9;
                if ((control & 0x40) != 0) p += 2;                                   // binding bitmap
                if ((control & 0x04) != 0 && p < a.Length) p += 1 + a[p];            // matching filter
                if ((control & 0x08) != 0 && p < a.Length) p += 1 + a[p];            // response filter
                if ((control & 0x10) != 0 && p + 1 < a.Length)
                {
                    int n = a[p];
                    if (n > 1 && p + 1 + n <= a.Length)
                    {
                        var r = new DroneReport { Source = "Remote ID, Wi-Fi Aware", TransmitterKey = "W" + mac };
                        if (RemoteId.Parse(a.Slice(p + 2, n - 1), r)) return r;
                    }
                }
            }
            i += 3 + len;
        }
        return null;
    }
}
