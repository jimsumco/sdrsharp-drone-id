using System;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace SDRSharp.DroneId.Core;

/// <summary>Growable split-complex sample buffer that can drop consumed samples from the front.</summary>
public sealed class IqBuffer
{
    public float[] Re = new float[1 << 16];
    public float[] Im = new float[1 << 16];
    public int Count;
    /// <summary>Absolute stream index of element 0.</summary>
    public long Origin;

    public void Reserve(int extra)
    {
        int need = Count + extra;
        if (need <= Re.Length) return;
        int size = Re.Length;
        while (size < need) size *= 2;
        Array.Resize(ref Re, size);
        Array.Resize(ref Im, size);
    }

    public void Append(ReadOnlySpan<float> re, ReadOnlySpan<float> im)
    {
        Reserve(re.Length);
        re.CopyTo(Re.AsSpan(Count));
        im.CopyTo(Im.AsSpan(Count));
        Count += re.Length;
    }

    public void DropFront(int n)
    {
        if (n <= 0) return;
        if (n > Count) n = Count;
        Array.Copy(Re, n, Re, 0, Count - n);
        Array.Copy(Im, n, Im, 0, Count - n);
        Count -= n;
        Origin += n;
    }

    public void Clear() { Count = 0; Origin = 0; }
}

public static class VectorMath
{
    /// <summary>Dot product of a real filter with split-complex samples.</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static void Dot(float[] h, int hOff, float[] re, float[] im, int xOff, int n, out float outRe, out float outIm)
    {
        ref float hr = ref MemoryMarshal.GetArrayDataReference(h);
        ref float rr = ref MemoryMarshal.GetArrayDataReference(re);
        ref float ir = ref MemoryMarshal.GetArrayDataReference(im);
        // Bounds are checked once here so the loop below can skip them.
        if (hOff < 0 || xOff < 0 || hOff + n > h.Length || xOff + n > re.Length || xOff + n > im.Length)
            throw new ArgumentOutOfRangeException(nameof(xOff));
        var sr = Vector<float>.Zero;
        var si = Vector<float>.Zero;
        int w = Vector<float>.Count, i = 0;
        for (; i <= n - w; i += w)
        {
            var c = Unsafe.ReadUnaligned<Vector<float>>(ref Unsafe.As<float, byte>(ref Unsafe.Add(ref hr, hOff + i)));
            sr += c * Unsafe.ReadUnaligned<Vector<float>>(ref Unsafe.As<float, byte>(ref Unsafe.Add(ref rr, xOff + i)));
            si += c * Unsafe.ReadUnaligned<Vector<float>>(ref Unsafe.As<float, byte>(ref Unsafe.Add(ref ir, xOff + i)));
        }
        float a = Vector.Sum(sr), b = Vector.Sum(si);
        for (; i < n; i++)
        {
            float c = h[hOff + i];
            a += c * re[xOff + i];
            b += c * im[xOff + i];
        }
        outRe = a;
        outIm = b;
    }

    public static double MeanPower(float[] re, float[] im, int off, int n)
    {
        if (n <= 0) return 0;
        double s = 0;
        int w = Vector<float>.Count, i = 0;
        var acc = Vector<float>.Zero;
        for (; i <= n - w; i += w)
        {
            var a = new Vector<float>(re, off + i);
            var b = new Vector<float>(im, off + i);
            acc += a * a + b * b;
        }
        s = Vector.Sum(acc);
        for (; i < n; i++) s += re[off + i] * re[off + i] + im[off + i] * im[off + i];
        return s / n;
    }

    public static float ToDb(double power) => (float)(10.0 * Math.Log10(Math.Max(power, 1e-15)));
}

/// <summary>
/// Shifts one channel to 0 Hz, low-pass filters it and resamples it to any output rate.
/// Windowed-sinc polyphase filter; streaming, with no gaps between calls.
/// </summary>
public sealed class ChannelTap
{
    private const int Phases = 256;
    private readonly float[] _taps;      // Phases * _n, each phase stored contiguously
    private readonly int _n;
    private readonly double _step;       // input samples per output sample
    private readonly double _mixStep;    // radians per input sample
    private readonly bool _passThrough;
    private double _mixPhase;
    private double _pos;                 // position of next output, relative to _hist[0]
    private readonly IqBuffer _hist = new();

    public double InputRate { get; }
    public double OutputRate { get; }
    /// <summary>Filter delay in input samples (output sample k is centred at input k*step).</summary>
    public int HalfTaps => _n / 2;

    public ChannelTap(double inputRate, double outputRate, double offsetHz, double cutoffHz, double transitionHz)
    {
        InputRate = inputRate;
        OutputRate = outputRate;
        _step = inputRate / outputRate;
        _mixStep = -2.0 * Math.PI * offsetHz / inputRate;
        _passThrough = Math.Abs(_step - 1.0) < 1e-9 && cutoffHz >= inputRate * 0.49;

        cutoffHz = Math.Min(cutoffHz, inputRate * 0.49);
        int n = (int)Math.Ceiling(5.5 * inputRate / Math.Max(transitionHz, 1));
        n = Math.Clamp(n, 16, 512);
        _n = (n + 7) & ~7;
        _taps = new float[Phases * _n];
        double fc = cutoffHz / inputRate;
        for (int p = 0; p < Phases; p++)
        {
            double frac = (double)p / Phases, sum = 0;
            for (int i = 0; i < _n; i++)
            {
                double t = i - (_n / 2) - frac;
                double x = 2.0 * Math.PI * fc * t;
                double sinc = Math.Abs(x) < 1e-9 ? 1.0 : Math.Sin(x) / x;
                double u = (t + _n / 2.0) / _n;
                double win = u <= 0 || u >= 1 ? 0 : 0.42 - 0.5 * Math.Cos(2 * Math.PI * u) + 0.08 * Math.Cos(4 * Math.PI * u);
                double v = sinc * win;
                _taps[p * _n + i] = (float)v;
                sum += v;
            }
            for (int i = 0; i < _n; i++) _taps[p * _n + i] = (float)(_taps[p * _n + i] / sum);
        }
        // Prime with zeros so that output 0 is centred on input 0.
        if (!_passThrough)
        {
            _hist.Reserve(_n);
            _hist.Count = _n / 2;
            _hist.Origin = -_n / 2;
        }
    }

    /// <summary>Appends the filtered channel to <paramref name="dest"/>.</summary>
    public void Process(float[] re, float[] im, int count, IqBuffer dest)
    {
        _hist.Reserve(count);
        Mix(re, im, count, _hist.Re, _hist.Im, _hist.Count);
        _hist.Count += count;

        if (_passThrough)
        {
            dest.Append(_hist.Re.AsSpan(0, _hist.Count), _hist.Im.AsSpan(0, _hist.Count));
            _hist.Count = 0;
            return;
        }

        int avail = _hist.Count - _n - 1;
        int maxOut = avail < _pos ? 0 : (int)((avail - _pos) / _step) + 1;
        dest.Reserve(maxOut);
        int o = dest.Count;
        while (_pos <= avail)
        {
            int ip = (int)_pos;
            int ph = (int)((_pos - ip) * Phases + 0.5);
            if (ph == Phases) { ph = 0; ip++; }
            VectorMath.Dot(_taps, ph * _n, _hist.Re, _hist.Im, ip, _n, out dest.Re[o], out dest.Im[o]);
            o++;
            _pos += _step;
        }
        dest.Count = o;
        int drop = (int)_pos;
        if (drop > _hist.Count) drop = _hist.Count;
        _hist.DropFront(drop);
        _pos -= drop;
    }

    private void Mix(float[] re, float[] im, int count, float[] dr, float[] di, int at)
    {
        if (_mixStep == 0)
        {
            Array.Copy(re, 0, dr, at, count);
            Array.Copy(im, 0, di, at, count);
            return;
        }
        // Restart the rotator every 256 samples so rounding errors cannot build up.
        int i = 0;
        double cs = Math.Cos(_mixStep), sn = Math.Sin(_mixStep);
        while (i < count)
        {
            int end = Math.Min(count, i + 256);
            double c = Math.Cos(_mixPhase), s = Math.Sin(_mixPhase);
            _mixPhase = Math.IEEERemainder(_mixPhase + _mixStep * (end - i), 2 * Math.PI);
            for (; i < end; i++)
            {
                float fc = (float)c, fs = (float)s, a = re[i], b = im[i];
                dr[at + i] = a * fc - b * fs;
                di[at + i] = a * fs + b * fc;
                double t = c * cs - s * sn;
                s = c * sn + s * cs;
                c = t;
            }
        }
    }
}

/// <summary>In-place radix-2 complex FFT on split arrays.</summary>
public sealed class Fft
{
    private readonly int _n;
    private readonly int[] _rev;
    private readonly float[] _cos, _sin;
    public int Size => _n;

    public Fft(int n)
    {
        if (n < 2 || (n & (n - 1)) != 0) throw new ArgumentException("FFT size must be a power of two", nameof(n));
        _n = n;
        _rev = new int[n];
        int bits = BitOperations.Log2((uint)n);
        for (int i = 0; i < n; i++)
        {
            int r = 0;
            for (int b = 0; b < bits; b++) if ((i & (1 << b)) != 0) r |= 1 << (bits - 1 - b);
            _rev[i] = r;
        }
        // Twiddles laid out stage by stage for sequential access.
        _cos = new float[n];
        _sin = new float[n];
        for (int half = 1; half < n; half <<= 1)
            for (int k = 0; k < half; k++)
            {
                double a = -Math.PI * k / half;
                _cos[half + k] = (float)Math.Cos(a);
                _sin[half + k] = (float)Math.Sin(a);
            }
    }

    public void Forward(float[] re, float[] im)
    {
        for (int i = 0; i < _n; i++)
        {
            int j = _rev[i];
            if (j > i)
            {
                (re[i], re[j]) = (re[j], re[i]);
                (im[i], im[j]) = (im[j], im[i]);
            }
        }
        int w = Vector<float>.Count;
        for (int half = 1; half < _n; half <<= 1)
        {
            for (int start = 0; start < _n; start += half << 1)
            {
                int k = 0;
                if (half >= w)
                {
                    for (; k <= half - w; k += w)
                    {
                        var c = new Vector<float>(_cos, half + k);
                        var s = new Vector<float>(_sin, half + k);
                        var br = new Vector<float>(re, start + half + k);
                        var bi = new Vector<float>(im, start + half + k);
                        var ar = new Vector<float>(re, start + k);
                        var ai = new Vector<float>(im, start + k);
                        var tr = br * c - bi * s;
                        var ti = br * s + bi * c;
                        (ar + tr).CopyTo(re, start + k);
                        (ai + ti).CopyTo(im, start + k);
                        (ar - tr).CopyTo(re, start + half + k);
                        (ai - ti).CopyTo(im, start + half + k);
                    }
                }
                for (; k < half; k++)
                {
                    int a = start + k, b = a + half;
                    float c = _cos[half + k], s = _sin[half + k];
                    float tr = re[b] * c - im[b] * s, ti = re[b] * s + im[b] * c;
                    re[b] = re[a] - tr; im[b] = im[a] - ti;
                    re[a] += tr; im[a] += ti;
                }
            }
        }
    }

    /// <summary>Unscaled inverse transform.</summary>
    public void Inverse(float[] re, float[] im) => Forward(im, re);
}

/// <summary>
/// Tracks the quiet-channel power so each packet can be given an SNR:
/// the lowest short-term power seen during the last one to two seconds.
/// </summary>
public sealed class NoiseFloor
{
    private readonly int _window, _perBucket;
    private double _current = double.MaxValue, _previous = double.MaxValue;
    private int _n;

    public NoiseFloor(double sampleRate, double windowSeconds)
    {
        _window = Math.Max(16, (int)(sampleRate * windowSeconds));
        _perBucket = (int)(sampleRate / _window);
    }

    public double Power
    {
        get
        {
            double p = Math.Min(_current, _previous);
            return p == double.MaxValue ? 1e-12 : p;
        }
    }

    public void Update(float[] re, float[] im, int off, int count)
    {
        for (int i = 0; i + _window <= count; i += _window)
        {
            double p = VectorMath.MeanPower(re, im, off + i, _window);
            if (p <= 0) continue;                    // gap in the stream, not a quiet channel
            if (p < _current) _current = p;
            if (++_n >= _perBucket) { _previous = _current; _current = double.MaxValue; _n = 0; }
        }
    }

    public float SnrDb(double signalPower) =>
        VectorMath.ToDb(Math.Max(signalPower - Power, Power * 1e-3) / Power);
}

public static class Crc
{
    private static readonly uint[] Table32 = Build32();
    private static uint[] Build32()
    {
        var t = new uint[256];
        for (uint i = 0; i < 256; i++)
        {
            uint c = i;
            for (int k = 0; k < 8; k++) c = (c & 1) != 0 ? (c >> 1) ^ 0xEDB88320u : c >> 1;
            t[i] = c;
        }
        return t;
    }

    /// <summary>IEEE 802.11 frame check over a frame whose last four bytes are the FCS.</summary>
    public static bool Check80211(ReadOnlySpan<byte> frame)
    {
        if (frame.Length < 5) return false;
        uint c = 0xFFFFFFFF;
        foreach (byte b in frame[..^4]) c = (c >> 8) ^ Table32[(c ^ b) & 0xFF];
        c = ~c;
        var f = frame[^4..];
        return f[0] == (byte)c && f[1] == (byte)(c >> 8) && f[2] == (byte)(c >> 16) && f[3] == (byte)(c >> 24);
    }

    /// <summary>LTE CRC24A; returns 0 when the trailing 24 bits match.</summary>
    public static uint Lte24A(ReadOnlySpan<byte> data)
    {
        uint c = 0;
        foreach (byte b in data)
        {
            c ^= (uint)b << 16;
            for (int k = 0; k < 8; k++) c = (c & 0x800000) != 0 ? ((c << 1) ^ 0x864CFB) & 0xFFFFFF : (c << 1) & 0xFFFFFF;
        }
        return c;
    }
}
