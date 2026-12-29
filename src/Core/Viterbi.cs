using System;

namespace SDRSharp.DroneId.Core;

/// <summary>Soft-decision decoder for the K=7 (133,171) code used by 802.11a/g.</summary>
public sealed class Viterbi
{
    private const int States = 64;
    private float[] _m = new float[States], _next = new float[States];
    private ulong[] _decisions = new ulong[4096];
    private static readonly byte[] Out = BuildOutputs();

    private static byte[] BuildOutputs()
    {
        // Index = 7-bit register with the newest bit on top.
        var o = new byte[128];
        for (int r = 0; r < 128; r++)
        {
            int a = System.Numerics.BitOperations.PopCount((uint)(r & 0b1011011)) & 1;   // 133 octal
            int b = System.Numerics.BitOperations.PopCount((uint)(r & 0b1111001)) & 1;   // 171 octal
            o[r] = (byte)(a | b << 1);
        }
        return o;
    }

    /// <param name="llr">Two values per bit; positive means the coded bit is more likely 0.</param>
    /// <param name="terminated">True when the encoder was flushed back to state 0.</param>
    public void Decode(ReadOnlySpan<float> llr, int nBits, byte[] bits, bool terminated)
    {
        if (_decisions.Length < nBits) _decisions = new ulong[nBits];
        Array.Fill(_m, -1e9f);
        _m[0] = 0;
        Span<float> branch = stackalloc float[4];
        for (int i = 0; i < nBits; i++)
        {
            float a = llr[2 * i], b = llr[2 * i + 1];
            branch[0] = a + b; branch[1] = b - a; branch[2] = a - b; branch[3] = -a - b;
            ulong dec = 0;
            for (int s = 0; s < States; s++)
            {
                // New state s holds the six newest bits; the bit shifted out picks the predecessor.
                int p0 = (s << 1) & 63, p1 = p0 | 1;
                float m0 = _m[p0] + branch[Out[s << 1]];
                float m1 = _m[p1] + branch[Out[(s << 1) | 1]];
                if (m1 > m0) { _next[s] = m1; dec |= 1UL << s; } else _next[s] = m0;
            }
            _decisions[i] = dec;
            (_m, _next) = (_next, _m);
            if ((i & 255) == 255)
            {
                float top = _m[0];
                for (int s = 1; s < States; s++) top = Math.Max(top, _m[s]);
                for (int s = 0; s < States; s++) _m[s] -= top;
            }
        }
        int state = 0;
        if (!terminated)
            for (int s = 1; s < States; s++) if (_m[s] > _m[state]) state = s;
        for (int i = nBits - 1; i >= 0; i--)
        {
            bits[i] = (byte)(state >> 5);
            state = ((state << 1) & 63) | (int)((_decisions[i] >> state) & 1);
        }
    }
}
