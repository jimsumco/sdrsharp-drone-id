using System;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// LTE (3GPP TS 36.212) rate de-matching and turbo decoding for the one block size DJI DroneID uses:
/// 1408 information bits sent in 7200 coded bits.
/// </summary>
public sealed class LteTurbo
{
    public const int K = 1408;
    public const int E = 7200;
    private const int D = K + 4;
    private const int F1 = 43, F2 = 88;          // interleaver parameters for K = 1408
    private static readonly int[] Perm =
        [0, 16, 8, 24, 4, 20, 12, 28, 2, 18, 10, 26, 6, 22, 14, 30, 1, 17, 9, 25, 5, 21, 13, 29, 3, 19, 11, 27, 7, 23, 15, 31];

    private readonly int[] _interleaver = new int[K];
    private readonly int[] _rateMap = new int[E];     // coded bit -> position in d0|d1|d2

    // Trellis: next state and parity for [state, input]
    private static readonly int[,] Next = new int[8, 2];
    private static readonly int[,] Par = new int[8, 2];

    private readonly float[] _d = new float[3 * D];
    private readonly float[] _sys1 = new float[K + 3], _par1 = new float[K + 3], _sys2 = new float[K + 3], _par2 = new float[K + 3];
    private readonly float[] _apr = new float[K + 3], _ext = new float[K + 3], _apr2 = new float[K + 3], _llr = new float[K + 3];
    private readonly float[] _alpha = new float[(K + 4) * 8], _beta = new float[(K + 4) * 8];

    static LteTurbo()
    {
        for (int s = 0; s < 8; s++)
            for (int u = 0; u < 2; u++)
            {
                int s1 = (s >> 2) & 1, s2 = (s >> 1) & 1, s3 = s & 1;
                int a = u ^ s2 ^ s3;                  // feedback 1 + D^2 + D^3
                Par[s, u] = a ^ s1 ^ s3;              // forward  1 + D + D^3
                Next[s, u] = a << 2 | s1 << 1 | s2;
            }
    }

    public LteTurbo()
    {
        for (int i = 0; i < K; i++) _interleaver[i] = (int)(((long)F1 * i + (long)F2 * i * i) % K);

        const int cols = 32;
        int rows = (D + cols - 1) / cols, kp = rows * cols, dummy = kp - D;
        var w = new int[3 * kp];
        for (int c = 0, k = 0; c < cols; c++)
            for (int r = 0; r < rows; r++, k++)
            {
                int src = Perm[c] + cols * r - dummy;
                w[k] = src;                                            // stream 0
                w[kp + 2 * k] = src < 0 ? -1 : D + src;                // stream 1
                int src2 = (Perm[c] + cols * r + 1) % kp - dummy;
                w[kp + 2 * k + 1] = src2 < 0 ? -1 : 2 * D + src2;      // stream 2
            }
        int j = 2 * rows;                                              // redundancy version 0
        for (int e = 0; e < E; j++)
        {
            int v = w[j % (3 * kp)];
            if (v >= 0) _rateMap[e++] = v;
        }
    }

    /// <summary>Decodes one block. <paramref name="soft"/> is positive where a 0 is more likely.</summary>
    /// <returns>True when the LTE CRC over the 176 output bytes matches.</returns>
    public bool Decode(float[] soft, byte[] output)
    {
        Array.Clear(_d);
        for (int e = 0; e < E; e++) _d[_rateMap[e]] += soft[e];

        for (int i = 0; i < K; i++)
        {
            _sys1[i] = _d[i];
            _par1[i] = _d[D + i];
            _par2[i] = _d[2 * D + i];
            _sys2[i] = _d[_interleaver[i]];
        }
        // Tail bits, in the order given by 36.212 section 5.1.3.2.2
        _sys1[K] = _d[K]; _par1[K] = _d[D + K];
        _sys1[K + 1] = _d[2 * D + K]; _par1[K + 1] = _d[K + 1];
        _sys1[K + 2] = _d[D + K + 1]; _par1[K + 2] = _d[2 * D + K + 1];
        _sys2[K] = _d[K + 2]; _par2[K] = _d[D + K + 2];
        _sys2[K + 1] = _d[2 * D + K + 2]; _par2[K + 1] = _d[K + 3];
        _sys2[K + 2] = _d[D + K + 3]; _par2[K + 2] = _d[2 * D + K + 3];

        Array.Clear(_apr); Array.Clear(_apr2);
        for (int it = 0; it < 8; it++)
        {
            MaxLogMap(_sys1, _par1, _apr);
            for (int i = 0; i < K; i++) _ext[i] = 0.75f * (_llr[i] - _sys1[i] - _apr[i]);
            for (int i = 0; i < K; i++) _apr2[i] = _ext[_interleaver[i]];
            MaxLogMap(_sys2, _par2, _apr2);
            Array.Clear(output);
            for (int i = 0; i < K; i++)
            {
                int p = _interleaver[i];
                _apr[p] = 0.75f * (_llr[i] - _sys2[i] - _apr2[i]);
                if (_llr[i] < 0) output[p >> 3] |= (byte)(0x80 >> (p & 7));
            }
            if (Crc.Lte24A(output.AsSpan(0, K / 8)) == 0)
            {
                foreach (byte b in output) if (b != 0) return true;    // all zeros also passes the CRC
                return false;
            }
        }
        return false;
    }

    private void MaxLogMap(float[] sys, float[] par, float[] apr)
    {
        const int n = K + 3;
        const float low = -1e20f;
        for (int s = 0; s < 8; s++) { _alpha[s] = s == 0 ? 0 : low; _beta[n * 8 + s] = s == 0 ? 0 : low; }
        for (int i = 0; i < n; i++)
        {
            float g = 0.5f * (sys[i] + (i < K ? apr[i] : 0)), q = 0.5f * par[i];
            int a = i * 8, b = a + 8;
            for (int s = 0; s < 8; s++) _alpha[b + s] = low;
            for (int s = 0; s < 8; s++)
            {
                float m = _alpha[a + s];
                for (int u = 0; u < 2; u++)
                {
                    float v = m + (u == 0 ? g : -g) + (Par[s, u] == 0 ? q : -q);
                    int t = b + Next[s, u];
                    if (v > _alpha[t]) _alpha[t] = v;
                }
            }
            float top = _alpha[b];
            for (int s = 1; s < 8; s++) top = Math.Max(top, _alpha[b + s]);
            for (int s = 0; s < 8; s++) _alpha[b + s] -= top;
        }
        for (int i = n - 1; i >= 0; i--)
        {
            float g = 0.5f * (sys[i] + (i < K ? apr[i] : 0)), q = 0.5f * par[i];
            int a = i * 8, b = a + 8;
            float best0 = low * 4, best1 = low * 4, top = low * 4;
            for (int s = 0; s < 8; s++)
            {
                float m0 = g + (Par[s, 0] == 0 ? q : -q) + _beta[b + Next[s, 0]];
                float m1 = -g + (Par[s, 1] == 0 ? q : -q) + _beta[b + Next[s, 1]];
                float m = Math.Max(m0, m1);
                _beta[a + s] = m;
                top = Math.Max(top, m);
                best0 = Math.Max(best0, _alpha[a + s] + m0);
                best1 = Math.Max(best1, _alpha[a + s] + m1);
            }
            for (int s = 0; s < 8; s++) _beta[a + s] -= top;
            _llr[i] = best0 - best1;
        }
    }
}
