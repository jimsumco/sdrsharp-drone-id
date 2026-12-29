using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Net;
using System.Net.Http;
using System.Threading;
using System.Threading.Tasks;

namespace SDRSharp.DroneId.UI;

/// <summary>
/// Loads map tiles for the visible area only, with a memory and disk cache,
/// following the OpenStreetMap tile usage policy.
/// </summary>
public sealed class TileStore : IDisposable
{
    public const string DefaultUrl = "https://tile.openstreetmap.org/{z}/{x}/{y}.png";
    private static readonly TimeSpan Fresh = TimeSpan.FromDays(7);
    private const int MaxInMemory = 300;

    private readonly Dictionary<(int, int, int), Bitmap> _memory = new();
    private readonly LinkedList<(int, int, int)> _order = new();
    private readonly HashSet<(int, int, int)> _loading = new();
    private readonly Dictionary<(int, int, int), DateTime> _failed = new();
    private readonly HttpClient _http;
    private readonly SemaphoreSlim _slots = new(4);
    private readonly CancellationTokenSource _stop = new();
    private readonly string _folder;
    private readonly string _url;

    /// <summary>Raised on a worker thread when a new tile is ready.</summary>
    public event Action? TileReady;
    public bool Offline { get; private set; }

    public TileStore(string url)
    {
        _url = url.Contains("{z}", StringComparison.Ordinal) ? url : DefaultUrl;
        _folder = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "SDRSharp.DroneId", "tiles",
            Uri.TryCreate(_url.Replace("{z}/{x}/{y}", "0", StringComparison.Ordinal), UriKind.Absolute, out var u) ? u.Host : "custom");
        _http = new HttpClient(new SocketsHttpHandler { AutomaticDecompression = DecompressionMethods.All }) { Timeout = TimeSpan.FromSeconds(20) };
        _http.DefaultRequestHeaders.UserAgent.ParseAdd("SDRSharp-DroneId-Plugin/1.0");
    }

    /// <summary>Returns the tile if it is in memory; otherwise starts loading it.</summary>
    public Bitmap? Get(int z, int x, int y)
    {
        var key = (z, x, y);
        if (_memory.TryGetValue(key, out var b)) return b;
        if (_loading.Contains(key) || (_failed.TryGetValue(key, out var until) && DateTime.UtcNow < until)) return null;
        _loading.Add(key);
        _ = LoadAsync(key);
        return null;
    }

    /// <summary>Same as <see cref="Get"/>, but never starts a download.</summary>
    public Bitmap? Peek(int z, int x, int y) => _memory.GetValueOrDefault((z, x, y));

    private readonly Queue<((int, int, int) Key, Bitmap? Tile)> _done = new();

    /// <summary>Moves finished downloads into the cache. Call on the UI thread before painting.</summary>
    public void Collect()
    {
        while (true)
        {
            ((int, int, int) key, Bitmap? tile) item;
            lock (_done) { if (_done.Count == 0) return; item = _done.Dequeue(); }
            _loading.Remove(item.key);
            Offline = item.tile == null;
            if (item.tile == null) { _failed[item.key] = DateTime.UtcNow.AddSeconds(30); continue; }
            _failed.Remove(item.key);
            _memory[item.key] = item.tile;
            _order.AddLast(item.key);
            while (_order.Count > MaxInMemory)
            {
                var old = _order.First!.Value;
                _order.RemoveFirst();
                if (_memory.Remove(old, out var dead)) dead.Dispose();
            }
        }
    }

    private async Task LoadAsync((int z, int x, int y) k)
    {
        Bitmap? tile = null;
        try
        {
            await _slots.WaitAsync(_stop.Token).ConfigureAwait(false);
            try { tile = await FetchAsync(k).ConfigureAwait(false); }
            finally { _slots.Release(); }
        }
        catch (Exception e) when (e is HttpRequestException or IOException or OperationCanceledException or UnauthorizedAccessException or ArgumentException) { }
        if (_stop.IsCancellationRequested) { tile?.Dispose(); return; }
        lock (_done) _done.Enqueue((k, tile));
        TileReady?.Invoke();
    }

    private async Task<Bitmap?> FetchAsync((int z, int x, int y) k)
    {
        string path = Path.Combine(_folder, k.z.ToString(), k.x.ToString(), k.y + ".png");
        var file = new FileInfo(path);
        if (file.Exists && DateTime.UtcNow - file.LastWriteTimeUtc < Fresh)
            return Decode(await File.ReadAllBytesAsync(path, _stop.Token).ConfigureAwait(false));

        var url = _url.Replace("{z}", k.z.ToString()).Replace("{x}", k.x.ToString()).Replace("{y}", k.y.ToString());
        using var request = new HttpRequestMessage(HttpMethod.Get, url);
        if (file.Exists) request.Headers.IfModifiedSince = file.LastWriteTimeUtc;
        try
        {
            using var reply = await _http.SendAsync(request, _stop.Token).ConfigureAwait(false);
            if (reply.StatusCode == HttpStatusCode.NotModified)
            {
                File.SetLastWriteTimeUtc(path, DateTime.UtcNow);
                return Decode(await File.ReadAllBytesAsync(path, _stop.Token).ConfigureAwait(false));
            }
            reply.EnsureSuccessStatusCode();
            var data = await reply.Content.ReadAsByteArrayAsync(_stop.Token).ConfigureAwait(false);
            var bitmap = Decode(data);
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(path)!);
                await File.WriteAllBytesAsync(path, data, _stop.Token).ConfigureAwait(false);
            }
            catch (IOException) { }                       // the map still works without a disk cache
            catch (UnauthorizedAccessException) { }
            return bitmap;
        }
        catch (HttpRequestException) when (file.Exists)
        {
            // Offline: an old tile is better than none.
            return Decode(await File.ReadAllBytesAsync(path, _stop.Token).ConfigureAwait(false));
        }
    }

    private static Bitmap Decode(byte[] data)
    {
        // Copy, because GDI+ keeps using the stream of the original.
        using var ms = new MemoryStream(data);
        using var img = Image.FromStream(ms);
        return new Bitmap(img);
    }

    public void Dispose()
    {
        _stop.Cancel();
        foreach (var b in _memory.Values) b.Dispose();
        _memory.Clear();
        _http.Dispose();
    }
}
