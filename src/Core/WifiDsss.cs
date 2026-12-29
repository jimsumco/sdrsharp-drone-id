using System;
using System.Collections.Generic;
using System.Numerics;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// 802.11b receiver for 1 and 2 Mbit/s frames with the long preamble, the format most 2.4 GHz beacons use.
/// Works at 20 samples per microsecond, so one Barker symbol is exactly 20 samples.
/// </summary>
public sealed class WifiDsssDecoder : IDecoder
{
    public const double Rate = 20e6;
    private const int Sym = 20;
    private const int History = 34 * Sym;
    private const int MaxBytes = 1600;
    private static readonly float[] Code = BuildCode();

    private readonly ChannelTap _tap;
    private readonly IqBuffer _iq = new();
    private readonly IqBuffer _y = new();       // Barker correlator output
    private readonly uint[] _scr = new uint[Sym];
    private readonly uint[] _bits = new uint[Sym];
    private readonly List<Receiver> _active = new();
    private readonly Action<DroneReport> _output;
    private readonly double _freq;
    private readonly NoiseFloor _noise = new(Rate, 20e-6);
    private long _next = History;               // absolute index of next correlator sample to scan

    public string Name { get; }
    public long FramesHeard { get; private set; }

    public WifiDsssDecoder(double inputRate, double centerHz, double channelHz, Action<DroneReport> output)
    {
        Name = $"Wi-Fi b {channelHz / 1e6:0}";
        _freq = channelHz;
        _output = output;
        _tap = new ChannelTap(inputRate, Rate, channelHz - centerHz, inputRate <= Rate ? inputRate * 0.5 : 10e6, 1.5e6);
    }

    private static float[] BuildCode()
    {
        int[] barker = [1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1];
        var c = new float[Sym];
        for (int i = 0; i < Sym; i++) c[i] = barker[(int)((i + 0.5) * 11 / Sym)];
        return c;
    }

    public void Process(float[] re, float[] im, int count)
    {
        int before = _iq.Count;
        _tap.Process(re, im, count, _iq);
        _noise.Update(_iq.Re, _iq.Im, before, _iq.Count - before);
        Correlate();
        Scan();
        for (int i = _active.Count - 1; i >= 0; i--)
        {
            var a = _active[i];
            if (!a.Run(_y)) continue;
            _active.RemoveAt(i);
            if (!a.Complete) continue;
            FramesHeard++;
            var r = WifiRemoteId.Parse(a.Frame.AsSpan(0, a.Length - 4));
            if (r == null) continue;
            r.SignalDbfs = VectorMath.ToDb(a.Power);
            r.SnrDb = _noise.SnrDb(a.Power);
            r.FrequencyHz = _freq;
            _output(r);
        }
        long keep = _next - History;
        foreach (var a in _active) keep = Math.Min(keep, a.Next - Sym);
        _y.DropFront((int)(keep - _y.Origin));
    }

    private void Correlate()
    {
        int n = _iq.Count - Sym;
        if (n <= 0) return;
        _y.Reserve(n);
        CorrelateChannel(_iq.Re, _y.Re, _y.Count, n);
        CorrelateChannel(_iq.Im, _y.Im, _y.Count, n);
        _y.Count += n;
        _iq.DropFront(n);
    }

    private static void CorrelateChannel(float[] x, float[] y, int at, int n)
    {
        int w = Vector<float>.Count, i = 0;
        for (; i <= n - w; i += w)
        {
            var s = Vector<float>.Zero;
            // The template is all +/-1, so this is only additions.
            for (int k = 0; k < Sym; k++)
            {
                var v = new Vector<float>(x, i + k);
                if (Code[k] > 0) s += v; else s -= v;
            }
            s.CopyTo(y, at + i);
        }
        for (; i < n; i++)
        {
            float s = 0;
            for (int k = 0; k < Sym; k++) s += Code[k] * x[i + k];
            y[at + i] = s;
        }
    }

    private void Scan()
    {
        const uint sfd = 0x05CF;                 // 0xF3A0 in transmit order
        float[] re = _y.Re, im = _y.Im;
        int start = (int)(_next - _y.Origin), end = _y.Count, ph = (int)(_next % Sym);
        for (int n = start; n < end; n++)
        {
            uint bit = re[n] * re[n - Sym] + im[n] * im[n - Sym] < 0 ? 1u : 0u;
            uint s = _scr[ph];
            uint d = (bit ^ (s >> 3) ^ (s >> 6)) & 1;
            _scr[ph] = (s << 1) | bit;
            uint b = (_bits[ph] << 1) | d;
            _bits[ph] = b;
            if ((b & 0xFFFF) == sfd && BitOperations.PopCount(b >> 16) >= 14) Start(n, _scr[ph]);
            if (++ph == Sym) ph = 0;
        }
        _next = _y.Origin + end;
    }

    private void Start(int n, uint scrambler)
    {
        double sumRe = 0, sumIm = 0, energy = 0;
        for (int k = 0; k < 32; k++)
        {
            int a = n - k * Sym, b = a - Sym;
            double zr = _y.Re[a] * _y.Re[b] + _y.Im[a] * _y.Im[b], zi = _y.Im[a] * _y.Re[b] - _y.Re[a] * _y.Im[b];
            if (zr < 0) { zr = -zr; zi = -zi; }
            sumRe += zr; sumIm += zi;
            energy += _y.Re[a] * _y.Re[a] + _y.Im[a] * _y.Im[a];
        }
        long at = _y.Origin + n;
        foreach (var other in _active)
        {
            if (Math.Abs(other.Start - at) >= Sym) continue;
            if (energy <= other.Energy) return;
            _active.Remove(other);               // neighbouring phase of the same frame, but stronger
            break;
        }
        if (_active.Count >= 4) return;
        _active.Add(new Receiver(at, energy, scrambler, Math.Atan2(sumIm, sumRe)));
    }

    private sealed class Receiver
    {
        public readonly long Start;
        public readonly double Energy;
        public long Next;
        public readonly byte[] Frame = new byte[MaxBytes];
        public int Length;
        public bool Complete;
        public double Power;
        private uint _scr;
        private readonly float _c, _s;
        private int _bitCount, _payloadBits;
        private ulong _header;
        private bool _fast;
        private double _power;
        private int _powerCount;

        public Receiver(long start, double energy, uint scrambler, double cfo)
        {
            Start = start; Energy = energy; _scr = scrambler;
            Next = start + Sym;
            _c = (float)Math.Cos(cfo); _s = (float)Math.Sin(cfo);
        }

        private uint Descramble(uint bit)
        {
            uint d = (bit ^ (_scr >> 3) ^ (_scr >> 6)) & 1;
            _scr = (_scr << 1) | bit;
            return d;
        }

        /// <summary>Returns true when finished, successfully or not.</summary>
        public bool Run(IqBuffer y)
        {
            for (; Next < y.Origin + y.Count; Next += Sym)
            {
                int n = (int)(Next - y.Origin), p = n - Sym;
                float a = y.Re[n] * y.Re[p] + y.Im[n] * y.Im[p], b = y.Im[n] * y.Re[p] - y.Re[n] * y.Im[p];
                float zr = a * _c + b * _s, zi = b * _c - a * _s;
                _power += y.Re[n] * y.Re[n] + y.Im[n] * y.Im[n];
                _powerCount++;
                if (_bitCount < 48)
                {
                    _header |= (ulong)Descramble(zr < 0 ? 1u : 0u) << _bitCount;
                    if (++_bitCount == 48 && !ParseHeader()) return true;
                    continue;
                }
                if (_fast)
                {
                    // Gray-coded quarter turns: 0 = 00, 90 = 01, 180 = 11, 270 = 10 (first bit first).
                    uint d0, d1;
                    if (Math.Abs(zr) >= Math.Abs(zi)) d0 = d1 = zr < 0 ? 1u : 0u;
                    else { d0 = zi < 0 ? 1u : 0u; d1 = d0 ^ 1; }
                    Push(Descramble(d0));
                    Push(Descramble(d1));
                }
                else Push(Descramble(zr < 0 ? 1u : 0u));
                if (_payloadBits == 16 && !WifiRemoteId.IsCandidate(Frame[0]) && Length > 200)
                    return true;                 // long data frame: not worth following
                if (_payloadBits >= Length * 8)
                {
                    Complete = Crc.Check80211(Frame.AsSpan(0, Length));
                    Power = _power / _powerCount / (Sym * Sym);
                    return true;
                }
            }
            return false;
        }

        private void Push(uint bit)
        {
            if (_payloadBits < Length * 8 && bit != 0) Frame[_payloadBits >> 3] |= (byte)(1 << (_payloadBits & 7));
            _payloadBits++;
        }

        private bool ParseHeader()
        {
            uint crc = 0xFFFF;
            for (int i = 0; i < 32; i++)
            {
                uint msb = ((crc >> 15) ^ (uint)(_header >> i)) & 1;
                crc = (crc << 1) & 0xFFFF;
                if (msb != 0) crc ^= 0x1021;
            }
            crc = ~crc & 0xFFFF;
            for (int i = 0; i < 16; i++)
                if (((_header >> (32 + i)) & 1) != ((crc >> (15 - i)) & 1)) return false;
            int signal = (int)(_header & 0xFF), us = (int)((_header >> 16) & 0xFFFF);
            _fast = signal == 0x14;
            if (!_fast && signal != 0x0A) return false;
            Length = _fast ? us / 4 : us / 8;
            return Length is >= 14 and <= MaxBytes;
        }
    }
}
