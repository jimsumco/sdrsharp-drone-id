using System;

namespace SDRSharp.DroneId.Core;

/// <summary>802.11a/g OFDM receiver (6 to 36 Mbit/s) that follows beacons and action frames only.</summary>
public sealed class WifiOfdmDecoder : IDecoder
{
    public const double Rate = 20e6;
    private const int MaxFrame = 1600;
    private const int MaxSamples = 480 + 80 * ((22 + MaxFrame * 8) / 24 + 3);

    private readonly ChannelTap _tap;
    private readonly IqBuffer _x = new();
    private readonly Action<DroneReport> _output;
    private readonly double _freq;
    private readonly NoiseFloor _noise = new(Rate, 20e-6);
    private readonly Fft _fft = new(64);
    private readonly Viterbi _viterbi = new();
    private int _pos;

    private readonly float[] _hr = new float[64], _hi = new float[64];
    private readonly float[] _fr = new float[64], _fi = new float[64];
    private readonly float[] _gr = new float[64], _gi = new float[64];
    private readonly float[] _soft = new float[48 * 6], _deint = new float[48 * 6];
    private float[] _llr = new float[1 << 16];
    private byte[] _bits = new byte[1 << 15];
    private readonly byte[] _frame = new byte[MaxFrame + 8];

    private static readonly int[] DataBins = BuildDataBins();
    private static readonly sbyte[] Ltf = BuildLtf();
    private static readonly float[] LtfRe = new float[64], LtfIm = new float[64];
    private static readonly sbyte[] PilotSign = BuildPilotSign();

    public string Name { get; }
    public long FramesHeard { get; private set; }
    /// <summary>Used by the tests to see every valid frame.</summary>
    public Action<byte[]>? RawFrame;
    public bool DecodeAllTypes;

    public WifiOfdmDecoder(double inputRate, double centerHz, double channelHz, Action<DroneReport> output)
    {
        Name = $"Wi-Fi g {channelHz / 1e6:0}";
        _freq = channelHz;
        _output = output;
        _tap = new ChannelTap(inputRate, Rate, channelHz - centerHz, 10e6, 1.5e6);
    }

    static WifiOfdmDecoder()
    {
        var f = new Fft(64);
        for (int k = -26; k <= 26; k++) LtfRe[k & 63] = Ltf[k + 26];
        f.Inverse(LtfRe, LtfIm);
    }

    private static int[] BuildDataBins()
    {
        var b = new int[48];
        int n = 0;
        for (int k = -26; k <= 26; k++)
            if (k != 0 && k != 7 && k != -7 && k != 21 && k != -21) b[n++] = k;
        return b;
    }

    private static sbyte[] BuildLtf()
    {
        const string s = "++--++-+-++++++--++-+-++++0+--++-+-+-----++--+-+-++++";
        var l = new sbyte[53];
        for (int i = 0; i < 53; i++) l[i] = (sbyte)(s[i] == '+' ? 1 : s[i] == '-' ? -1 : 0);
        return l;
    }

    private static sbyte[] BuildPilotSign()
    {
        // The pilot polarity is the all-ones scrambler sequence.
        var p = new sbyte[127];
        int s = 0x7F;
        for (int i = 0; i < 127; i++)
        {
            int bit = ((s >> 6) ^ (s >> 3)) & 1;
            s = ((s << 1) | bit) & 0x7F;
            p[i] = (sbyte)(bit != 0 ? -1 : 1);
        }
        return p;
    }

    public void Process(float[] re, float[] im, int count)
    {
        int before = _x.Count;
        _tap.Process(re, im, count, _x);
        _noise.Update(_x.Re, _x.Im, before, _x.Count - before);
        Scan();
        if (_pos > 256)
        {
            _x.DropFront(_pos - 128);
            _pos = 128;
        }
    }

    /// <summary>Decodes whatever is left at the end of a recording.</summary>
    public void Flush()
    {
        _x.Append(new float[MaxSamples], new float[MaxSamples]);
        Scan();
    }

    private void Scan()
    {
        const int win = 48, lag = 16;
        int limit = _x.Count - MaxSamples;
        float[] re = _x.Re, im = _x.Im;
        double minPower = _noise.Power * 1.4 * win;
        while (_pos < limit)
        {
            int n = _pos, run = 0;
            double pr = 0, pi = 0, e = 0;
            for (int k = 0; k < win; k++)
            {
                int a = n + k, b = a + lag;
                pr += re[b] * re[a] + im[b] * im[a];
                pi += im[b] * re[a] - re[b] * im[a];
                e += re[b] * re[b] + im[b] * im[b];
            }
            bool found = false;
            // Restart the running sums regularly so rounding errors stay small.
            int stop = Math.Min(limit, n + 4096);
            for (; n < stop; n++)
            {
                if (e > minPower && pr * pr + pi * pi > 0.3 * e * e)
                {
                    if (++run >= 48) { found = true; break; }
                }
                else run = 0;
                int a0 = n, b0 = n + lag, a1 = n + win, b1 = a1 + lag;
                pr += re[b1] * re[a1] + im[b1] * im[a1] - re[b0] * re[a0] - im[b0] * im[a0];
                pi += im[b1] * re[a1] - re[b1] * im[a1] - im[b0] * re[a0] + re[b0] * im[a0];
                e += re[b1] * re[b1] + im[b1] * im[b1] - re[b0] * re[b0] - im[b0] * im[b0];
            }
            if (!found)
            {
                _pos = n - run;                  // keep a plateau that is still growing
                if (n >= limit) return;
                continue;
            }
            int used = TryFrame(n - 47, Math.Atan2(pi, pr) / lag);
            _pos = used > 0 ? n - 47 + used : n + 40;
        }
    }

    /// <summary>Returns the number of samples used by the frame, or 0 if there was none.</summary>
    private int TryFrame(int start, double coarse)
    {
        // The two long training symbols follow within about 200 samples of the detection point.
        double best = 0;
        int t1 = -1;
        double energy = VectorMath.MeanPower(_x.Re, _x.Im, start + 100, 200) * 64;
        double last = 0;
        Span<double> mag = stackalloc double[320];
        double cs = Math.Cos(coarse), sn = Math.Sin(coarse);
        for (int k = 0; k < 320; k++)
        {
            double r = 0, i = 0, c = 1, s = 0;
            for (int j = 0; j < 64; j++)
            {
                double xr = _x.Re[start + k + j], xi = _x.Im[start + k + j];
                double yr = xr * c + xi * s, yi = xi * c - xr * s;     // remove coarse offset
                r += yr * LtfRe[j] + yi * LtfIm[j];
                i += yi * LtfRe[j] - yr * LtfIm[j];
                double t = c * cs - s * sn; s = c * sn + s * cs; c = t;
            }
            mag[k] = r * r + i * i;
            if (k >= 64)
            {
                last = Math.Min(mag[k], mag[k - 64]) + 0.25 * (mag[k] + mag[k - 64]);
                if (last > best) { best = last; t1 = k - 64; }
            }
        }
        // A perfect match would give energy * 64 * 52.
        if (t1 < 0 || best / 1.5 < 0.2 * energy * 64 * 52) return 0;

        int l1 = start + t1;
        double ar = 0, ai = 0;
        for (int j = 0; j < 64; j++)
        {
            int a = l1 + j, b = a + 64;
            ar += _x.Re[b] * _x.Re[a] + _x.Im[b] * _x.Im[a];
            ai += _x.Im[b] * _x.Re[a] - _x.Re[b] * _x.Im[a];
        }
        double fine = Math.Atan2(ai, ar) / 64;
        // Unwrap with the coarse estimate; the fine one repeats every 1/64 cycle.
        double w = fine + Math.Round((coarse - fine) * 64 / (2 * Math.PI)) * 2 * Math.PI / 64;

        const int early = 3;                          // start inside the guard interval
        int origin = l1 - early;
        LoadSymbol(origin, origin, w, 0);
        Array.Copy(_fr, _gr, 64); Array.Copy(_fi, _gi, 64);
        LoadSymbol(origin + 64, origin, w, 0);
        double sig = 0, err = 0;
        for (int k = -26; k <= 26; k++)
        {
            int b = k & 63;
            float l = Ltf[k + 26];
            _hr[b] = 0.5f * (_gr[b] + _fr[b]) * l;
            _hi[b] = 0.5f * (_gi[b] + _fi[b]) * l;
            sig += _hr[b] * _hr[b] + _hi[b] * _hi[b];
            double dr = _gr[b] - _fr[b], di = _gi[b] - _fi[b];
            err += dr * dr + di * di;
        }
        float n0 = (float)Math.Max(err / 104, sig / 53 * 1e-4);

        // SIGNAL field
        int sym0 = origin + 128 + 16;
        double tilt = w * Rate / (2 * Math.PI) / _freq;   // sample clock error follows carrier error
        LoadSymbol(sym0, origin, w, 0);
        DemapSymbol(1, 0, n0, _soft);
        Deinterleave(_soft, 48, 1, _llr, 0);
        _viterbi.Decode(_llr, 24, _bits, true);
        int rate = _bits[0] << 3 | _bits[1] << 2 | _bits[2] << 1 | _bits[3];
        int length = 0, parity = 0;
        for (int i = 0; i < 12; i++) length |= _bits[5 + i] << i;
        for (int i = 0; i < 18; i++) parity ^= _bits[i];
        if (parity != 0 || _bits[4] != 0) return 0;
        for (int i = 18; i < 24; i++) if (_bits[i] != 0) return 0;
        (int bpsc, int num, int den) = rate switch
        {
            0b1101 => (1, 1, 2), 0b1111 => (1, 3, 4), 0b0101 => (2, 1, 2), 0b0111 => (2, 3, 4),
            0b1001 => (4, 1, 2), 0b1011 => (4, 3, 4), 0b0001 => (6, 2, 3), 0b0011 => (6, 3, 4), _ => (0, 0, 1)
        };
        if (bpsc == 0 || length < 14) return 0;
        int cbps = 48 * bpsc, dbps = cbps * num / den;
        int symbols = (16 + 8 * length + 6 + dbps - 1) / dbps;
        int total = sym0 + 80 + symbols * 80 - 16 - start;
        // Skip over frames that cannot be beacons, so busy channels stay cheap.
        if (length > MaxFrame || bpsc == 6) return total;
        if (start + total + 64 > _x.Count) return total;
        if (_llr.Length < (symbols + 1) * dbps * 2 + 64) Array.Resize(ref _llr, (symbols + 2) * dbps * 2 + 64);
        if (_bits.Length < (symbols + 1) * dbps) Array.Resize(ref _bits, (symbols + 2) * dbps);

        int peek = Math.Min(symbols, (16 + 16 + 40 + dbps - 1) / dbps);
        for (int s = 0; s < symbols; s++)
        {
            int at = sym0 + 80 * (s + 1);
            LoadSymbol(at, origin, w, tilt * (at - origin));
            DemapSymbol(bpsc, s + 1, n0, _soft);
            Deinterleave(_soft, cbps, bpsc, _deint, 0);
            Depuncture(_deint, cbps, num, den, _llr, s * dbps * 2);
            if (s == peek - 1 && peek < symbols && !DecodeAllTypes)
            {
                _viterbi.Decode(_llr, peek * dbps, _bits, false);
                Descramble(32);
                if (!WifiRemoteId.IsCandidate(ReadByte(16))) return total;
            }
        }
        int nBits = 16 + 8 * length + 6;
        _viterbi.Decode(_llr, nBits, _bits, true);
        Descramble(nBits);
        for (int i = 0; i < length; i++) _frame[i] = ReadByte(16 + 8 * i);
        if (!Crc.Check80211(_frame.AsSpan(0, length))) return total;

        FramesHeard++;
        RawFrame?.Invoke(_frame.AsSpan(0, length).ToArray());
        var report = WifiRemoteId.Parse(_frame.AsSpan(0, length - 4));
        if (report != null)
        {
            double p = VectorMath.MeanPower(_x.Re, _x.Im, l1, 128);
            report.SignalDbfs = VectorMath.ToDb(p);
            report.SnrDb = _noise.SnrDb(p);
            report.FrequencyHz = _freq;
            _output(report);
        }
        return total;
    }

    private byte ReadByte(int bit)
    {
        int v = 0;
        for (int i = 0; i < 8; i++) v |= _bits[bit + i] << i;
        return (byte)v;
    }

    private void Descramble(int n)
    {
        // The first seven service bits are zero, so they reveal the scrambler state.
        int s = 0;
        for (int i = 0; i < 7; i++) s = s << 1 | _bits[i];
        for (int i = 0; i < 7; i++) _bits[i] = 0;
        for (int i = 7; i < n; i++)
        {
            int b = ((s >> 6) ^ (s >> 3)) & 1;
            s = (s << 1 | b) & 0x7F;
            _bits[i] ^= (byte)b;
        }
    }

    /// <summary>Transforms 64 samples with the carrier offset removed; <paramref name="late"/> undoes clock drift.</summary>
    private void LoadSymbol(int at, int origin, double w, double late)
    {
        double ph = -w * (at - origin), c = Math.Cos(ph), s = Math.Sin(ph), cs = Math.Cos(w), sn = -Math.Sin(w);
        for (int j = 0; j < 64; j++)
        {
            double xr = _x.Re[at + j], xi = _x.Im[at + j];
            _fr[j] = (float)(xr * c - xi * s);
            _fi[j] = (float)(xr * s + xi * c);
            double t = c * cs - s * sn; s = c * sn + s * cs; c = t;
        }
        _fft.Forward(_fr, _fi);
        if (late == 0) return;
        for (int k = -26; k <= 26; k++)
        {
            double a = -2 * Math.PI * k * late / 64;
            float ca = (float)Math.Cos(a), sa = (float)Math.Sin(a);
            int b = k & 63;
            float r = _fr[b], i = _fi[b];
            _fr[b] = r * ca - i * sa;
            _fi[b] = r * sa + i * ca;
        }
    }

    private void DemapSymbol(int bpsc, int index, float n0, float[] soft)
    {
        // Common phase from the four pilots
        float pr = 0, pi = 0;
        int sign = PilotSign[index % 127];
        ReadOnlySpan<int> pilots = [-21, -7, 7, 21];
        for (int i = 0; i < 4; i++)
        {
            int b = pilots[i] & 63, q = i == 3 ? -sign : sign;
            pr += q * (_fr[b] * _hr[b] + _fi[b] * _hi[b]);
            pi += q * (_fi[b] * _hr[b] - _fr[b] * _hi[b]);
        }
        float m = MathF.Sqrt(pr * pr + pi * pi) + 1e-20f;
        pr /= m; pi /= m;
        for (int d = 0; d < 48; d++)
        {
            int b = DataBins[d] & 63;
            float yr = _fr[b] * _hr[b] + _fi[b] * _hi[b], yi = _fi[b] * _hr[b] - _fr[b] * _hi[b];
            float r = (yr * pr + yi * pi) / n0, i = (yi * pr - yr * pi) / n0;
            float h2 = (_hr[b] * _hr[b] + _hi[b] * _hi[b]) / n0;
            // Positive = bit 0. In 802.11 mapping bit 0 is the negative side.
            switch (bpsc)
            {
                case 1: soft[d] = -r; break;
                case 2: soft[2 * d] = -r; soft[2 * d + 1] = -i; break;
                default:
                    float two = h2 * 0.63245553f;         // 2/sqrt(10)
                    soft[4 * d] = -r; soft[4 * d + 1] = MathF.Abs(r) - two;
                    soft[4 * d + 2] = -i; soft[4 * d + 3] = MathF.Abs(i) - two;
                    break;
            }
        }
    }

    private static void Deinterleave(float[] src, int cbps, int bpsc, float[] dst, int at)
    {
        int s = Math.Max(bpsc / 2, 1);
        for (int k = 0; k < cbps; k++)
        {
            int i = cbps / 16 * (k % 16) + k / 16;
            int j = s * (i / s) + (i + cbps - 16 * i / cbps) % s;
            dst[at + k] = src[j];
        }
    }

    private static void Depuncture(float[] src, int cbps, int num, int den, float[] dst, int at)
    {
        if (num == 1) { Array.Copy(src, 0, dst, at, cbps); return; }
        int n = 0;
        // Rate 3/4 sends A1 B1 A2 B3 out of every six coded bits.
        for (int i = 0; i < cbps; i += 4, n += 6)
        {
            dst[at + n] = src[i]; dst[at + n + 1] = src[i + 1]; dst[at + n + 2] = src[i + 2];
            dst[at + n + 3] = 0; dst[at + n + 4] = 0; dst[at + n + 5] = src[i + 3];
        }
    }
}
