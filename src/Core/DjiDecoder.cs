using System;
using System.Buffers.Binary;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// Receiver for DJI's own DroneID bursts (OcuSync 2 and 3 generation): 10 MHz LTE-like OFDM,
/// sent about every 640 ms on changing channels.
/// Waveform facts come from the NDSS'23 DroneID paper and proto17/dji_droneid (MIT licence).
/// </summary>
public sealed class DjiDecoder : IDecoder
{
    public const double OccupiedHz = 9.1e6;
    private const double Rate = 15.36e6;
    private const double SearchRate = Rate / 4;
    private const int N = 1024, Cp = 72, SymLen = N + Cp;
    private const int BlockFft = 1024, Template = N / 4;
    private const int Lead = 3 * SymLen + 80 + 400;        // samples kept before the first sync symbol
    private const int SegmentLen = Lead + 6 * SymLen + 600;

    /// <summary>Channels seen in published captures.</summary>
    public static readonly double[] Channels24 = [2414.5e6, 2429.5e6, 2444.5e6, 2459.5e6, 2399.5e6, 2474.5e6];
    public static readonly double[] Channels58 = [5756.5e6, 5776.5e6, 5796.5e6, 5741.5e6, 5816.5e6, 5831.5e6];

    private readonly ChannelTap _search;
    private readonly IqBuffer _s = new();
    private readonly IqBuffer _raw = new();
    private readonly Action<DroneReport> _output;
    private readonly double _inRate, _offset, _freq;
        private readonly Fft _bfft = new(BlockFft), _fft = new(N);
    private readonly float[] _tr = new float[BlockFft], _ti = new float[BlockFft];
    private readonly float[] _br = new float[BlockFft], _bi = new float[BlockFft];
    private readonly LteTurbo _turbo = new();
    private readonly float[] _soft = new float[LteTurbo.E];
    private readonly byte[] _bytes = new byte[LteTurbo.K / 8];
    private static readonly float[] Zc1Re = new float[601], Zc1Im = new float[601], Zc2Re = new float[601], Zc2Im = new float[601];
    private static readonly sbyte[] Scramble = Gold(LteTurbo.E, 0x12345678);
    private long _lastTry = long.MinValue / 2;
    private long _pending = -1;
    private float _pendingScore;

    public string Name { get; }
    public long FramesHeard { get; private set; }
    /// <summary>Sync patterns seen, including those that could not be decoded.</summary>
    public long BurstsSeen { get; private set; }
    public Action<byte[]>? RawFrame;

    static DjiDecoder()
    {
        ZadoffChu(600, Zc1Re, Zc1Im);
        ZadoffChu(147, Zc2Re, Zc2Im);
    }

    public DjiDecoder(double inputRate, double centerHz, double channelHz, Action<DroneReport> output)
    {
        Name = $"DJI {channelHz / 1e6:0.0}";
        _output = output;
        _inRate = inputRate;
        _freq = channelHz;
        _offset = channelHz - centerHz;
        _search = new ChannelTap(inputRate, SearchRate, _offset, 1.55e6, 0.6e6);

        // Reference for the search: the middle quarter of the first sync symbol.
        for (int c = -120; c <= 120; c++)
        {
            if (c == 0) continue;
            _tr[c & (Template - 1)] = Zc1Re[c + 300];
            _ti[c & (Template - 1)] = Zc1Im[c + 300];
        }
        var small = new Fft(Template);
        var a = _tr.AsSpan(0, Template).ToArray();
        var b = _ti.AsSpan(0, Template).ToArray();
        small.Inverse(a, b);
        double e = 0;
        for (int i = 0; i < Template; i++) e += a[i] * a[i] + b[i] * b[i];
        float g = (float)(1 / Math.Sqrt(e));
        Array.Clear(_tr); Array.Clear(_ti);
        for (int i = 0; i < Template; i++) { _tr[i] = a[i] * g; _ti[i] = b[i] * g; }
        _bfft.Forward(_tr, _ti);
    }

    private static void ZadoffChu(int root, float[] re, float[] im)
    {
        for (int n = 0; n < 601; n++)
        {
            double a = -Math.PI * ((long)root * n * (n + 1) % 1202) / 601.0;
            re[n] = (float)Math.Cos(a);
            im[n] = (float)Math.Sin(a);
        }
    }

    /// <summary>LTE Gold sequence as +1 (bit 0) and -1 (bit 1).</summary>
    private static sbyte[] Gold(int length, uint seed)
    {
        const int nc = 1600;
        uint x1 = 1, x2 = seed & 0x7FFFFFFF;
        var c = new sbyte[length];
        for (int n = 0; n < nc + length; n++)
        {
            if (n >= nc) c[n - nc] = (sbyte)(((x1 ^ x2) & 1) != 0 ? -1 : 1);
            uint f1 = (x1 ^ (x1 >> 3)) & 1, f2 = (x2 ^ (x2 >> 1) ^ (x2 >> 2) ^ (x2 >> 3)) & 1;
            x1 = (x1 >> 1) | f1 << 30;
            x2 = (x2 >> 1) | f2 << 30;
        }
        return c;
    }

    public void Process(float[] re, float[] im, int count)
    {
        _raw.Append(re.AsSpan(0, count), im.AsSpan(0, count));
        _search.Process(re, im, count, _s);
        Search();

        // Keep enough history to go back to the start of a burst.
        long keep = _s.Origin * 4 - Lead - 64;
        if (_pending >= 0) keep = Math.Min(keep, _pending - Lead - 64);
        long rawKeep = (long)(keep * _inRate / Rate) - 1024;
        if (rawKeep > _raw.Origin) _raw.DropFront((int)Math.Min(rawKeep - _raw.Origin, _raw.Count));
    }

    /// <summary>Pushes the end of a recording through.</summary>
    public void Flush()
    {
        var z = new float[(int)(_inRate * 0.002)];
        Process(z, z, z.Length);
    }

    private void Search()
    {
        const int hop = BlockFft - Template;
        const float threshold = 0.13f;
        while (true)
        {
            // A found burst is decoded once all of it has arrived.
            if (_pending >= 0 && RawEnd() >= _pending + 6 * SymLen + 700)
            {
                long at = _pending;
                _pending = -1;
                _lastTry = at;
                BurstsSeen++;
                TryBurst(at);
            }
            if (_s.Count < BlockFft + Template) return;
            Array.Copy(_s.Re, 0, _br, 0, BlockFft);
            Array.Copy(_s.Im, 0, _bi, 0, BlockFft);
            double e = VectorMath.MeanPower(_s.Re, _s.Im, 0, Template) * Template;
            _bfft.Forward(_br, _bi);
            for (int i = 0; i < BlockFft; i++)
            {
                float a = _br[i], b = _bi[i], c = _tr[i], d = _ti[i];
                _br[i] = a * c + b * d;                   // multiply by the conjugate reference
                _bi[i] = b * c - a * d;
            }
            _bfft.Inverse(_br, _bi);
            const float scale = 1f / ((float)BlockFft * BlockFft);
            for (int i = 0; i < hop; i++)
            {
                float m = (_br[i] * _br[i] + _bi[i] * _bi[i]) * scale;
                if (m > threshold * e && e > 1e-14)
                {
                    float score = (float)(m / e);
                    long at = (_s.Origin + i) * 4;
                    if (_pending >= 0 && at - _pending < 400) { if (score > _pendingScore) { _pending = at; _pendingScore = score; } }
                    else if (_pending < 0 && at - _lastTry > 5000) { _pending = at; _pendingScore = score; }
                }
                e += _s.Re[i + Template] * _s.Re[i + Template] + _s.Im[i + Template] * _s.Im[i + Template]
                   - _s.Re[i] * _s.Re[i] - _s.Im[i] * _s.Im[i];
            }
            _s.DropFront(hop);
        }
    }

    private double RawEnd() => (_raw.Origin + _raw.Count) * (Rate / _inRate);

    /// <param name="sync">Approximate start of the first sync symbol, in 15.36 MHz samples.</param>
    private void TryBurst(long sync)
    {
        // Cut the burst out at full bandwidth.
        double firstIn = (sync - Lead) * (_inRate / Rate);
        long i0 = (long)Math.Floor(firstIn);
        int need = (int)((SegmentLen + 64) * (_inRate / Rate)) + 600;
        int at = (int)(i0 - _raw.Origin);
        if (at < 0 || at >= _raw.Count) return;
        need = Math.Min(need, _raw.Count - at);
        var tap = new ChannelTap(_inRate, Rate, _offset, 5.2e6, 1.6e6);
        var x = new IqBuffer();
        tap.Process(_raw.Re.AsSpan(at, need).ToArray(), _raw.Im.AsSpan(at, need).ToArray(), need, x);
        if (x.Count < SegmentLen) return;

        // 1. Timing and fine offset from the cyclic prefixes of the eight common symbols.
        //    Relative to the first sync symbol's body, symbol s starts at s * SymLen (last one 8 later).
        int bestT = 0;
        double best = 0, bestRe = 0, bestIm = 0, bestE = 1;
        for (int t = Lead - 200; t <= Lead + 200; t++)
        {
            double cr = 0, ci = 0, en = 0;
            for (int s = -2; s <= 5; s++)
            {
                int o = t + s * SymLen + (s == 5 ? 8 : 0) - Cp;
                for (int k = 0; k < Cp; k += 2)
                {
                    float ar = x.Re[o + k], ai = x.Im[o + k], br = x.Re[o + k + N], bi = x.Im[o + k + N];
                    cr += br * ar + bi * ai;
                    ci += bi * ar - br * ai;
                    en += ar * ar + ai * ai + br * br + bi * bi;
                }
            }
            double m = (cr * cr + ci * ci) / (en * en + 1e-30);
            if (m > best) { best = m; bestT = t; bestRe = cr; bestIm = ci; bestE = en; }
        }
        if (best < 0.004) return;
        double cfo = Math.Atan2(bestIm, bestRe) / N;
        int body = bestT - 8;                              // sit a little inside the prefix

        // 2. Whole-carrier offset: only the right one makes both sync symbols agree on the channel.
        var y1 = Symbol(x, body, body, cfo);
        var y2 = Symbol(x, body + 2 * SymLen, body, cfo);
        int shift = 0;
        double top = 0, total = 0;
        for (int k = -16; k <= 16; k++)
        {
            double sr = 0, si = 0;
            for (int c = -300; c <= 300; c++)
            {
                if (c == 0) continue;
                int b = (c + k) & (N - 1), z = c + 300;
                Div(y1, b, Zc1Re[z], Zc1Im[z], out float ar, out float ai);
                Div(y2, b, Zc2Re[z], Zc2Im[z], out float br, out float bi);
                sr += br * ar + bi * ai;
                si += bi * ar - br * ai;
            }
            double m = sr * sr + si * si;
            total += m;
            if (m > top) { top = m; shift = k; }
        }
        if (top < 4 * total / 33) return;
        cfo += 2 * Math.PI * shift / N;

        // 3. Channel estimate from both sync symbols, smoothed over neighbouring carriers.
        y1 = Symbol(x, body, body, cfo);
        y2 = Symbol(x, body + 2 * SymLen, body, cfo);
        var hr = new float[601]; var hi = new float[601];
        double tr = 0, ti = 0;
        for (int c = -300; c <= 300; c++)
        {
            if (c == 0) continue;
            int b = c & (N - 1), z = c + 300;
            Div(y1, b, Zc1Re[z], Zc1Im[z], out float ar, out float ai);
            Div(y2, b, Zc2Re[z], Zc2Im[z], out float br, out float bi);
            tr += br * ar + bi * ai; ti += bi * ar - br * ai;
        }
        double drift = Math.Atan2(ti, tr) / 2;             // left-over phase per symbol
        double c2 = Math.Cos(2 * drift), s2 = Math.Sin(2 * drift), slopeRe = 0, slopeIm = 0, diff = 0, power = 0;
        for (int c = -300; c <= 300; c++)
        {
            int b = c & (N - 1), z = c + 300;
            if (c == 0) continue;
            Div(y1, b, Zc1Re[z], Zc1Im[z], out float ar, out float ai);
            Div(y2, b, Zc2Re[z], Zc2Im[z], out float br, out float bi);
            float dr = (float)(br * c2 + bi * s2), di = (float)(bi * c2 - br * s2);
            hr[z] = 0.5f * (ar + dr); hi[z] = 0.5f * (ai + di);
            diff += (ar - dr) * (ar - dr) + (ai - di) * (ai - di);
            power += hr[z] * hr[z] + hi[z] * hi[z];
        }
        hr[300] = 0.5f * (hr[299] + hr[301]); hi[300] = 0.5f * (hi[299] + hi[301]);
        for (int z = 1; z < 601; z++)
        {
            slopeRe += hr[z] * hr[z - 1] + hi[z] * hi[z - 1];
            slopeIm += hi[z] * hr[z - 1] - hr[z] * hi[z - 1];
        }
        Smooth(hr, hi, Math.Atan2(slopeIm, slopeRe), 5);
        float noise = (float)Math.Max(diff / 1200, power / 600 * 1e-3);

        // 4. Soft bits from the six data symbols, descrambled on the way.
        int[] symbols = [-2, -1, 1, 3, 4, 5];
        int e0 = 0;
        foreach (int s in symbols)
        {
            var y = Symbol(x, body + s * SymLen + (s == 5 ? 8 : 0), body, cfo);
            double p = -drift * s;
            float pc = (float)Math.Cos(p), ps = (float)Math.Sin(p);
            for (int c = -300; c <= 300; c++)
            {
                if (c == 0) continue;
                int b = c & (N - 1), z = c + 300;
                float r = y.re[b] * hr[z] + y.im[b] * hi[z], i = y.im[b] * hr[z] - y.re[b] * hi[z];
                float ur = r * pc - i * ps, ui = r * ps + i * pc;
                _soft[e0] = ur / noise * Scramble[e0]; e0++;
                _soft[e0] = ui / noise * Scramble[e0]; e0++;
            }
        }
        if (!_turbo.Decode(_soft, _bytes)) return;

        FramesHeard++;
        RawFrame?.Invoke((byte[])_bytes.Clone());
        double sig = VectorMath.MeanPower(x.Re, x.Im, body - 2 * SymLen, 7 * SymLen);
        var report = DjiPacket.Parse(_bytes);
        report.FrequencyHz = _freq;
        report.SignalDbfs = VectorMath.ToDb(sig);
        report.SnrDb = VectorMath.ToDb(power / 600 / noise);
        _output(report);
    }

    private (float[] re, float[] im) Symbol(IqBuffer x, int at, int phaseRef, double w)
    {
        var re = new float[N]; var im = new float[N];
        double ph = -w * (at - phaseRef), c = Math.Cos(ph), s = Math.Sin(ph), cs = Math.Cos(w), sn = -Math.Sin(w);
        for (int j = 0; j < N; j++)
        {
            re[j] = (float)(x.Re[at + j] * c - x.Im[at + j] * s);
            im[j] = (float)(x.Re[at + j] * s + x.Im[at + j] * c);
            double t = c * cs - s * sn; s = c * sn + s * cs; c = t;
        }
        _fft.Forward(re, im);
        return (re, im);
    }

    // The reference has unit magnitude, so dividing equals multiplying by its conjugate.
    private static void Div((float[] re, float[] im) y, int b, float zr, float zi, out float r, out float i)
    {
        r = y.re[b] * zr + y.im[b] * zi;
        i = y.im[b] * zr - y.re[b] * zi;
    }

    private static void Smooth(float[] re, float[] im, double slope, int half)
    {
        int n = re.Length;
        var a = new double[n]; var b = new double[n];
        for (int k = 0; k < n; k++)
        {
            double c = Math.Cos(-slope * k), s = Math.Sin(-slope * k);
            a[k] = re[k] * c - im[k] * s; b[k] = re[k] * s + im[k] * c;
        }
        for (int k = 0; k < n; k++)
        {
            int l = Math.Max(0, k - half), h = Math.Min(n - 1, k + half);
            double sa = 0, sb = 0;
            for (int j = l; j <= h; j++) { sa += a[j]; sb += b[j]; }
            sa /= h - l + 1; sb /= h - l + 1;
            double c = Math.Cos(slope * k), s = Math.Sin(slope * k);
            re[k] = (float)(sa * c - sb * s); im[k] = (float)(sa * s + sb * c);
        }
    }
}

/// <summary>Reads the fields of a DJI DroneID frame. Pilot and home positions in the frame are not read.</summary>
public static class DjiPacket
{
    private const double RadToDeg = 180.0 / Math.PI * 1e-7;

    public static DroneReport Parse(ReadOnlySpan<byte> b)
    {
        var r = new DroneReport { Source = "DJI DroneID", AircraftType = "Multirotor" };
        // b[0] = length, b[1] = 0x10 (flight telemetry) or 0x11 (free-text flight info), b[2] = version
        if (b[1] == 0x11 && b[0] >= 20)
        {
            string id = RemoteId.Ascii(b.Slice(2, 16));
            if (id.Length >= 10)
            {
                r.Serial = id;
                r.TransmitterKey = "D" + id;
                r.Model = "DJI drone";
                return r;
            }
        }
        bool known = b[1] == 0x10 && (b[2] is 1 or 2) && b[0] is >= 60 and <= 120;
        string serial = known ? RemoteId.Ascii(b.Slice(7, 16)) : "";
        double lon = BinaryPrimitives.ReadInt32LittleEndian(b[23..]) * RadToDeg;
        double lat = BinaryPrimitives.ReadInt32LittleEndian(b[27..]) * RadToDeg;
        if (!known || Math.Abs(lat) > 90 || Math.Abs(lon) > 180)
        {
            r.Model = "DJI drone";
            r.TransmitterKey = "D-unreadable";
            r.Note = "Frame received, but its contents are encrypted or in an unknown format.";
            return r;
        }
        r.Serial = serial.Length > 0 ? serial : null;
        r.TransmitterKey = "D" + serial;
        if (lat != 0 || lon != 0) { r.Latitude = lat; r.Longitude = lon; }
        // DJI publishes no units. Published decoders disagree, so these come from checking a real take-off
        // capture: only metres / 0.1 m / cm per second fit the terrain height and the climb between frames.
        r.AltitudeM = BinaryPrimitives.ReadInt16LittleEndian(b[31..]);
        r.AltitudeReference = "DJI";
        r.HeightM = BinaryPrimitives.ReadInt16LittleEndian(b[33..]) / 10.0;
        double north = BinaryPrimitives.ReadInt16LittleEndian(b[35..]) / 100.0;
        double east = BinaryPrimitives.ReadInt16LittleEndian(b[37..]) / 100.0;
        r.VerticalMps = BinaryPrimitives.ReadInt16LittleEndian(b[39..]) / 100.0;
        r.SpeedMps = Math.Sqrt(north * north + east * east);
        if (r.SpeedMps >= 0.5) r.TrackDeg = (Math.Atan2(east, north) * 180 / Math.PI + 360) % 360;
        // The product code sits after yaw, time, pilot and home positions; version 1 has three angles instead.
        int code = b[2] == 2 ? b[67] : b[55];
        r.Model = DroneModels.FromDjiCode(code);
        return r;
    }
}
