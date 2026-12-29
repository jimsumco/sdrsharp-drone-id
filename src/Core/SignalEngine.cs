using System;
using System.Buffers;
using System.Collections.Generic;
using System.Linq;
using System.Threading;

namespace SDRSharp.DroneId.Core;

/// <summary>
/// Takes IQ from SDR# and hands it to one thread per channel decoder.
/// The radio thread only copies samples; if a decoder falls behind, its oldest work is skipped.
/// </summary>
public sealed unsafe class SignalEngine : IDisposable
{
    private sealed class Block
    {
        public float[] Re = [], Im = [];
        public int Count, Users;
        public void Release()
        {
            if (Interlocked.Decrement(ref Users) != 0) return;
            ArrayPool<float>.Shared.Return(Re);
            ArrayPool<float>.Shared.Return(Im);
        }
    }

    private sealed class Worker
    {
        public readonly Target Target;
        public readonly IDecoder Decoder;
        public long Taken, Dropped;
        private readonly Queue<Block> _queue = new();
        private readonly Thread _thread;
        private readonly int _maxQueue;
        private bool _stop;
        public string? Error;

        public Worker(Target target, IDecoder decoder, int maxQueue)
        {
            Target = target; Decoder = decoder; _maxQueue = maxQueue;
            _thread = new Thread(Loop) { IsBackground = true, Name = "DroneId " + decoder.Name };
            _thread.Start();
        }

        public void Post(Block b)
        {
            lock (_queue)
            {
                Interlocked.Increment(ref Taken);
                if (_queue.Count >= _maxQueue || _stop) { Interlocked.Increment(ref Dropped); b.Release(); return; }
                _queue.Enqueue(b);
                Monitor.Pulse(_queue);
            }
        }

        public void Stop()
        {
            lock (_queue)
            {
                _stop = true;
                while (_queue.Count > 0) _queue.Dequeue().Release();
                Monitor.Pulse(_queue);
            }
        }

        private void Loop()
        {
            while (true)
            {
                Block b;
                lock (_queue)
                {
                    while (_queue.Count == 0 && !_stop) Monitor.Wait(_queue);
                    if (_stop) return;
                    b = _queue.Dequeue();
                }
                try { Decoder.Process(b.Re, b.Im, b.Count); }
                catch (Exception e)
                {
                    // A decoder fault must never take SDR# down with it.
                    Error = e.GetType().Name + ": " + e.Message;
                    lock (_queue) _stop = true;
                }
                finally { b.Release(); }
                if (Error != null) { Stop(); return; }
            }
        }
    }

    public readonly record struct Status(Target Target, string Name, long Frames, double DropRatio, string? Error);

    private readonly object _sync = new();
    private volatile Worker[] _workers = [];
    private Block? _fill;
    private float _dcRe, _dcIm;
    private int _blockSize = 32768;
    private bool _disposed;
    private readonly long[] _heardBefore = new long[Enum.GetValues<SignalKind>().Length];

    public double CenterHz { get; private set; }
    public double SampleRate { get; private set; }
    public event Action<DroneReport>? Report;

    /// <summary>Rebuilds the decoders when tuning or sample rate changed. Cheap when nothing changed.</summary>
    public void Configure(double centerHz, double rate)
    {
        lock (_sync)
        {
            if (_disposed || (centerHz == CenterHz && rate == SampleRate)) return;
            CenterHz = centerHz;
            SampleRate = rate;
            foreach (var w in _workers)
            {
                w.Stop();
                _heardBefore[(int)w.Target.Kind] += w.Decoder.FramesHeard;
            }
            if (rate <= 0) { _workers = []; return; }
            _blockSize = Math.Clamp((int)(rate * 0.002), 4096, 65536);
            int maxQueue = Math.Max(8, (int)(rate * 0.25 / _blockSize));      // a quarter second
            _workers = ScanPlan.Receivable(centerHz, rate)
                .Select(t => new Worker(t, t.CreateDecoder(rate, centerHz, r => Report?.Invoke(r)), maxQueue)).ToArray();
        }
    }

    /// <summary>Called on the radio thread with interleaved I/Q floats.</summary>
    public void Submit(float* iq, int length)
    {
        var workers = _workers;
        if (workers.Length == 0 || length <= 0) return;
        int i = 0;
        while (i < length)
        {
            var f = _fill;
            if (f == null)
            {
                int size = _blockSize;
                f = _fill = new Block { Re = ArrayPool<float>.Shared.Rent(size), Im = ArrayPool<float>.Shared.Rent(size) };
            }
            int n = Math.Min(length - i, Math.Min(_blockSize, f.Re.Length) - f.Count);
            if (n > 0)
            {
                // Subtract the slowly varying DC spike that zero-IF radios such as HackRF add.
                double sr = 0, si = 0;
                float dr = _dcRe, di = _dcIm;
                fixed (float* re = &f.Re[f.Count], im = &f.Im[f.Count])
                {
                    float* p = iq + 2 * i;
                    for (int k = 0; k < n; k++)
                    {
                        float a = p[2 * k], b = p[2 * k + 1];
                        sr += a; si += b;
                        re[k] = a - dr; im[k] = b - di;
                    }
                }
                float g = Math.Min(1f, n / (float)(_blockSize * 8));
                _dcRe += ((float)(sr / n) - dr) * g;
                _dcIm += ((float)(si / n) - di) * g;
                f.Count += n;
                i += n;
            }
            if (f.Count >= Math.Min(_blockSize, f.Re.Length))
            {
                _fill = null;
                f.Users = workers.Length;
                foreach (var w in workers) w.Post(f);
            }
        }
    }

    /// <summary>Valid frames received since the plugin started, over all channels visited.</summary>
    public long Heard(SignalKind kind)
    {
        lock (_sync) return _heardBefore[(int)kind] + _workers.Where(w => w.Target.Kind == kind).Sum(w => w.Decoder.FramesHeard);
    }

    public IReadOnlyList<Status> GetStatus() => _workers
        .Select(w => new Status(w.Target, w.Decoder.Name, w.Decoder.FramesHeard,
            w.Taken == 0 ? 0 : (double)w.Dropped / w.Taken, w.Error)).ToList();

    public void Dispose()
    {
        lock (_sync)
        {
            _disposed = true;
            foreach (var w in _workers) w.Stop();
            _workers = [];
        }
    }
}
