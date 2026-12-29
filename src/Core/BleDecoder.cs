using System;
using System.Numerics;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// Receives Bluetooth LE advertising packets (1M PHY) on one advertising channel
/// and extracts Remote ID messages from them.
/// </summary>
public sealed class BleDecoder : IDecoder
{
    private const int Sps = 4;
    private const double Rate = 1e6 * Sps;
    private const uint AccessAddress = 0x8E89BED6;
    private const int MaxPdu = 2 + 37 + 3;
    private const int Tail = (40 + MaxPdu * 8) * Sps + 64;

    private readonly ChannelTap _tap;
    private readonly IqBuffer _iq = new();
    private readonly Action<DroneReport> _output;
    private readonly byte[] _whitening;
    private readonly double _freq;
    private readonly NoiseFloor _noise = new(Rate, 40e-6);
    private float[] _d = new float[1 << 16];
    private int _dValid;                 // discriminator samples already computed
    private int _pos;                    // next sample to scan
    private readonly uint[,] _shift = new uint[3, Sps];
    private readonly byte[] _pdu = new byte[MaxPdu];
    public string Name { get; }
    public long FramesHeard { get; private set; }

    public static readonly (int Channel, double Hz)[] Channels = [(37, 2402e6), (38, 2426e6), (39, 2480e6)];

    public BleDecoder(double inputRate, double centerHz, int channel, double channelHz, Action<DroneReport> output)
    {
        Name = $"Bluetooth ch {channel}";
        _freq = channelHz;
        _output = output;
        _tap = new ChannelTap(inputRate, Rate, channelHz - centerHz, 0.7e6, 0.7e6);
        _whitening = Whitening(channel, MaxPdu);
    }

    private static byte[] Whitening(int channel, int bytes)
    {
        var w = new byte[bytes];
        int lfsr = 0x40 | channel;       // position 0 is the MSB of this 7-bit register
        for (int i = 0; i < bytes * 8; i++)
        {
            int bit = lfsr & 1;
            w[i >> 3] |= (byte)(bit << (i & 7));
            lfsr >>= 1;
            if (bit != 0) lfsr ^= 0x44;
        }
        return w;
    }

    public void Process(float[] re, float[] im, int count)
    {
        int before = _iq.Count;
        _tap.Process(re, im, count, _iq);
        _noise.Update(_iq.Re, _iq.Im, before, _iq.Count - before);
        if (_d.Length < _iq.Count) Array.Resize(ref _d, _iq.Re.Length);

        // Phase advance over one symbol; +/- a quarter turn for the two tones.
        for (int n = Math.Max(_dValid, Sps); n < _iq.Count; n++)
        {
            float a = _iq.Re[n], b = _iq.Im[n], c = _iq.Re[n - Sps], d = _iq.Im[n - Sps];
            _d[n] = MathF.Atan2(b * c - a * d, a * c + b * d);
        }
        _dValid = _iq.Count;

        int limit = _iq.Count - Tail;
        for (int n = Math.Max(_pos, 40 * Sps); n < limit; n++)
        {
            int ph = n & (Sps - 1);
            bool hit = false;
            // Three slicing levels cover oscillator errors up to about +/-200 kHz.
            for (int t = 0; t < 3; t++)
            {
                uint s = (_shift[t, ph] >> 1) | (_d[n] > (t - 1) * 0.7f ? 0x80000000u : 0u);
                _shift[t, ph] = s;
                hit |= BitOperations.PopCount(s ^ AccessAddress) <= 2;
            }
            if (hit && TryPacket(n, out int end))
            {
                // Refill the bit histories on the far side of the packet.
                n = Math.Min(end, limit - 1);
                Array.Clear(_shift);
            }
            _pos = n + 1;
        }

        int drop = _pos - 64 * Sps;
        drop &= ~(Sps - 1);              // keeps the sampling phase numbering intact
        if (drop > 0)
        {
            Array.Copy(_d, drop, _d, 0, _iq.Count - drop);
            _iq.DropFront(drop);
            _dValid -= drop;
            _pos -= drop;
        }
    }

    /// <param name="n">Sample at which the last access address bit was sliced.</param>
    private bool TryPacket(int n, out int end)
    {
        end = n;
        // Try the detected sampling phase first, then its neighbours.
        for (int k = 0; k < 4; k++)
        {
            int at = n + k switch { 0 => 1, 1 => 0, 2 => 2, _ => -1 };
            float ones = 0, zeros = 0;
            int no = 0, nz = 0;
            for (int i = 0; i < 32; i++)
            {
                float v = _d[at - (31 - i) * Sps];
                if (((AccessAddress >> i) & 1) != 0) { ones += v; no++; } else { zeros += v; nz++; }
            }
            float threshold = 0.5f * (ones / no + zeros / nz);
            if (ones / no - zeros / nz < 0.6f) continue;

            int len = 2, bytes = 0;
            for (; bytes < len + 3 || bytes < 2; bytes++)
            {
                int v = 0;
                for (int b = 0; b < 8; b++)
                    if (_d[at + (bytes * 8 + b + 1) * Sps] > threshold) v |= 1 << b;
                _pdu[bytes] = (byte)(v ^ _whitening[bytes]);
                if (bytes == 1)
                {
                    int l = _pdu[1] & 0x3F;
                    if (l is < 6 or > 37) break;
                    len = 2 + l;
                }
            }
            if (bytes < len + 3 || len < 8) continue;
            if (Crc24(_pdu.AsSpan(0, len)) != (uint)(_pdu[len] | _pdu[len + 1] << 8 | _pdu[len + 2] << 16)) continue;

            end = at + (len + 3) * 8 * Sps;
            FramesHeard++;
            var r = ParseAdvert(_pdu.AsSpan(0, len));
            if (r != null)
            {
                double p = VectorMath.MeanPower(_iq.Re, _iq.Im, n - 31 * Sps, end - n + 31 * Sps);
                r.SignalDbfs = VectorMath.ToDb(p);
                r.SnrDb = _noise.SnrDb(p);
                r.FrequencyHz = _freq;
                _output(r);
            }
            return true;
        }
        return false;
    }

    private static uint Crc24(ReadOnlySpan<byte> data)
    {
        uint c = 0xAAAAAA;               // 0x555555 bit-reversed
        foreach (byte v in data)
        {
            c ^= v;
            for (int k = 0; k < 8; k++) c = (c & 1) != 0 ? (c >> 1) ^ 0xDA6000 : c >> 1;
        }
        return c;
    }

    private static DroneReport? ParseAdvert(ReadOnlySpan<byte> pdu)
    {
        int type = pdu[0] & 0xF;
        if (type is not (0 or 2 or 6)) return null;     // connectable, non-connectable, scannable adverts
        for (int i = 8; i + 1 < pdu.Length;)
        {
            int len = pdu[i];
            if (len == 0 || i + 1 + len > pdu.Length) break;
            var ad = pdu.Slice(i + 1, len);
            // Service data for UUID 0xFFFA, application code 0x0D, then a counter and one message.
            if (len >= 5 + RemoteId.MessageSize && ad[0] == 0x16 && ad[1] == 0xFA && ad[2] == 0xFF && ad[3] == 0x0D)
            {
                Span<byte> mac = stackalloc byte[6];
                for (int k = 0; k < 6; k++) mac[k] = pdu[7 - k];
                var r = new DroneReport { Source = "Remote ID, Bluetooth", TransmitterKey = "B" + Convert.ToHexString(mac) };
                return RemoteId.Parse(ad[5..], r) ? r : null;
            }
            i += 1 + len;
        }
        return null;
    }
}
