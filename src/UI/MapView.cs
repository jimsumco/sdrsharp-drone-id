using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using SDRSharp.DroneId.Core;
using SDRSharp.DroneId.Location;

namespace SDRSharp.DroneId.UI;

/// <summary>Street map with drones, their trails and the user's own rough position.</summary>
public sealed class MapView : Control
{
    private const int TileSize = 256, MinZoom = 2, MaxZoom = 19;
    private const string Attribution = "© OpenStreetMap contributors";
    private static readonly Color[] Palette =
    [
        Color.FromArgb(200, 40, 40), Color.FromArgb(25, 95, 190), Color.FromArgb(125, 50, 160),
        Color.FromArgb(190, 85, 0), Color.FromArgb(0, 115, 95), Color.FromArgb(170, 25, 105),
    ];

    private readonly TileStore _tiles;
    private int _zoom = 4;
    private double _cx, _cy;                 // map centre in world pixels at the current zoom
    private Point _dragFrom;
    private bool _dragging, _moved;
    private Rectangle _attributionBox;
    private IReadOnlyList<DroneTrack> _drones = [];
    private int _selected = -1;
    private bool _userMovedMap;

    private RoughPosition? _me;              // drawn here and read nowhere else

    public event Action<int>? DroneClicked;
    /// <summary>When set, the next click reports a map position instead of selecting.</summary>
    public Action<double, double>? PickPosition;

    public static Color ColorFor(int number) => Palette[(number - 1) % Palette.Length];

    public MapView(string tileUrl)
    {
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw | ControlStyles.Selectable, true);
        BackColor = Color.FromArgb(214, 218, 220);
        _tiles = new TileStore(tileUrl);
        _tiles.TileReady += () => { try { if (IsHandleCreated) BeginInvoke(Invalidate); } catch (InvalidOperationException) { } };
        CenterOn(39.5, -98.35);
    }

    // ---- projection -------------------------------------------------------------------------
    private static double World(int zoom) => TileSize * (double)(1L << zoom);
    private static double LonToX(double lon, int z) => (lon + 180) / 360 * World(z);
    private static double LatToY(double lat, int z)
    {
        double s = Math.Sin(Math.Clamp(lat, -85.05, 85.05) * Math.PI / 180);
        return (0.5 - Math.Log((1 + s) / (1 - s)) / (4 * Math.PI)) * World(z);
    }
    private static double XToLon(double x, int z) => x / World(z) * 360 - 180;
    private static double YToLat(double y, int z) => Math.Atan(Math.Sinh(Math.PI * (1 - 2 * y / World(z)))) * 180 / Math.PI;

    private PointF ToScreen(double lat, double lon) =>
        new((float)(LonToX(lon, _zoom) - _cx + Width / 2.0), (float)(LatToY(lat, _zoom) - _cy + Height / 2.0));

    private double MetersPerPixel(double lat) => Math.Cos(lat * Math.PI / 180) * 40075016.7 / World(_zoom);

    private void CenterOn(double lat, double lon)
    {
        _cx = LonToX(lon, _zoom);
        _cy = LatToY(lat, _zoom);
        Invalidate();
    }

    // ---- content ----------------------------------------------------------------------------
    public void SetUserPosition(RoughPosition? p)
    {
        _me = p;
        if (p != null && !_userMovedMap && !_drones.Any(HasPosition))
        {
            _zoom = p.RadiusM > 10000 ? 9 : 12;
            CenterOn(p.Latitude, p.Longitude);
        }
        Invalidate();
    }

    public void SetDrones(IReadOnlyList<DroneTrack> drones, int selected)
    {
        bool first = !_drones.Any(HasPosition) && drones.Any(HasPosition);
        _drones = drones;
        _selected = selected;
        if (!_userMovedMap && !_dragging && (first || drones.Any(OffScreen))) ShowAll();
        Invalidate();
    }

    private bool OffScreen(DroneTrack t)
    {
        if (t.Latitude == null || DateTime.UtcNow - t.LastUtc > TimeSpan.FromSeconds(30)) return false;
        var p = ToScreen(t.Latitude.Value, t.Longitude!.Value);
        return p.X < 0 || p.Y < 0 || p.X > Width || p.Y > Height;
    }

    private static bool HasPosition(DroneTrack t) => t.Latitude != null;

    public void Focus(DroneTrack t)
    {
        if (t.Latitude == null) return;
        if (_zoom < 14) _zoom = 15;
        CenterOn(t.Latitude.Value, t.Longitude!.Value);
    }

    /// <summary>Fits all drones, and the user's area if it is close enough to matter.</summary>
    public void ShowAll()
    {
        var pts = _drones.Where(HasPosition).Select(d => (Lat: d.Latitude!.Value, Lon: d.Longitude!.Value)).ToList();
        if (pts.Count == 0 && _me == null) return;
        if (_me != null && (pts.Count == 0 || (Math.Abs(pts[0].Lat - _me.Latitude) < 0.3 && Math.Abs(pts[0].Lon - _me.Longitude) < 0.4)))
            pts.Add((_me.Latitude, _me.Longitude));
        double n = pts.Max(p => p.Lat), s = pts.Min(p => p.Lat), e = pts.Max(p => p.Lon), w = pts.Min(p => p.Lon);
        _zoom = 15;
        while (_zoom > MinZoom && (LonToX(e, _zoom) - LonToX(w, _zoom) > Width * 0.75 || LatToY(s, _zoom) - LatToY(n, _zoom) > Height * 0.7)) _zoom--;
        CenterOn((n + s) / 2, (e + w) / 2);
        _userMovedMap = false;
    }

    // ---- mouse ------------------------------------------------------------------------------
    protected override void OnMouseDown(MouseEventArgs e)
    {
        base.OnMouseDown(e);
        Focus();
        if (e.Button != MouseButtons.Left) return;
        _dragging = true; _moved = false;
        _dragFrom = e.Location;
    }

    protected override void OnMouseMove(MouseEventArgs e)
    {
        base.OnMouseMove(e);
        if (_dragging)
        {
            int dx = e.X - _dragFrom.X, dy = e.Y - _dragFrom.Y;
            if (!_moved && Math.Abs(dx) + Math.Abs(dy) < 5) return;
            _moved = _userMovedMap = true;
            _cx -= dx; _cy -= dy;
            _dragFrom = e.Location;
            Invalidate();
            return;
        }
        Cursor = PickPosition != null ? Cursors.Cross
            : _attributionBox.Contains(e.Location) || Hit(e.Location) != null || ButtonAt(e.Location) != 0 ? Cursors.Hand : Cursors.Default;
    }

    protected override void OnMouseUp(MouseEventArgs e)
    {
        base.OnMouseUp(e);
        bool click = _dragging && !_moved;
        _dragging = false;
        if (!click) return;
        switch (ButtonAt(e.Location))
        {
            case 1: ZoomAt(1, new Point(Width / 2, Height / 2)); return;
            case 2: ZoomAt(-1, new Point(Width / 2, Height / 2)); return;
            case 3: ShowAll(); return;
        }
        if (PickPosition != null)
        {
            var pick = PickPosition;
            PickPosition = null;
            pick(YToLat(_cy + e.Y - Height / 2.0, _zoom), XToLon(_cx + e.X - Width / 2.0, _zoom));
            return;
        }
        if (_attributionBox.Contains(e.Location))
        {
            try { System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo("https://www.openstreetmap.org/copyright") { UseShellExecute = true }); }
            catch (System.ComponentModel.Win32Exception) { }
            return;
        }
        if (Hit(e.Location) is DroneTrack t) DroneClicked?.Invoke(t.Number);
    }

    protected override void OnMouseWheel(MouseEventArgs e)
    {
        base.OnMouseWheel(e);
        if (e is HandledMouseEventArgs h) h.Handled = true;
        ZoomAt(Math.Sign(e.Delta), e.Location);
    }

    private void ZoomAt(int step, Point at)
    {
        int z = Math.Clamp(_zoom + step, MinZoom, MaxZoom);
        if (z == _zoom) return;
        double f = World(z) / World(_zoom), ox = at.X - Width / 2.0, oy = at.Y - Height / 2.0;
        _cx = (_cx + ox) * f - ox;
        _cy = (_cy + oy) * f - oy;
        _zoom = z;
        _userMovedMap = true;
        Invalidate();
    }

    private DroneTrack? Hit(Point p) => _drones.Where(HasPosition)
        .Select(d => (d, s: ToScreen(d.Latitude!.Value, d.Longitude!.Value)))
        .Where(v => Math.Abs(v.s.X - p.X) < Scaled(16) && Math.Abs(v.s.Y - p.Y) < Scaled(16)).Select(v => v.d).FirstOrDefault();

    private int Scaled(int v) => v * DeviceDpi / 96;
    private Rectangle ButtonRect(int i) => new(Scaled(8), Scaled(8) + (i - 1) * Scaled(30), Scaled(28), Scaled(28));
    private int ButtonAt(Point p) { for (int i = 1; i <= 3; i++) if (ButtonRect(i).Contains(p)) return i; return 0; }

    // ---- painting ---------------------------------------------------------------------------
    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        _tiles.Collect();
        DrawTiles(g);
        g.SmoothingMode = SmoothingMode.AntiAlias;
        g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
        DrawMe(g);
        foreach (var d in _drones.Where(HasPosition).OrderBy(d => d.Number == _selected)) DrawTrail(g, d);
        foreach (var d in _drones.Where(HasPosition).OrderBy(d => d.Number == _selected)) DrawDrone(g, d);
        DrawButtons(g);
        DrawFooter(g);
    }

    private void DrawTiles(Graphics g)
    {
        g.InterpolationMode = InterpolationMode.NearestNeighbor;
        g.PixelOffsetMode = PixelOffsetMode.Half;
        double left = _cx - Width / 2.0, top = _cy - Height / 2.0;
        int max = 1 << _zoom;
        for (int ty = (int)Math.Floor(top / TileSize); ty * (double)TileSize < top + Height; ty++)
        {
            if (ty < 0 || ty >= max) continue;
            for (int tx = (int)Math.Floor(left / TileSize); tx * (double)TileSize < left + Width; tx++)
            {
                int wx = ((tx % max) + max) % max;
                int sx = (int)Math.Round(tx * (double)TileSize - left), sy = (int)Math.Round(ty * (double)TileSize - top);
                var dst = new Rectangle(sx, sy, TileSize, TileSize);
                var tile = _tiles.Get(_zoom, wx, ty);
                if (tile != null) { g.DrawImage(tile, dst, 0, 0, tile.Width, tile.Height, GraphicsUnit.Pixel); continue; }
                // While it loads, stretch the matching part of a lower zoom level.
                for (int up = 1; up <= 5 && _zoom - up >= 0; up++)
                {
                    var parent = _tiles.Peek(_zoom - up, wx >> up, ty >> up);
                    if (parent == null) continue;
                    float size = parent.Width / (float)(1 << up);
                    g.DrawImage(parent, dst, (wx & ((1 << up) - 1)) * size, (ty & ((1 << up) - 1)) * size, size, size, GraphicsUnit.Pixel);
                    break;
                }
            }
        }
        g.PixelOffsetMode = PixelOffsetMode.Default;
    }

    private void DrawMe(Graphics g)
    {
        if (_me == null) return;
        var p = ToScreen(_me.Latitude, _me.Longitude);
        float r = Math.Max(Scaled(14), (float)(_me.RadiusM / MetersPerPixel(_me.Latitude)));
        if (r < 20000)
        {
            using var fill = new SolidBrush(Color.FromArgb(40, 20, 110, 220));
            using var edge = new Pen(Color.FromArgb(170, 20, 110, 220), 1.5f);
            g.FillEllipse(fill, p.X - r, p.Y - r, 2 * r, 2 * r);
            g.DrawEllipse(edge, p.X - r, p.Y - r, 2 * r, 2 * r);
        }
        Label(g, "Your area (only you see this)", p.X, p.Y - Scaled(9), Color.FromArgb(15, 75, 160), true);
    }

    private static void DrawTrailLine(Graphics g, PointF[] pts, Color c)
    {
        using var halo = new Pen(Color.FromArgb(200, 255, 255, 255), 5) { LineJoin = LineJoin.Round };
        using var line = new Pen(c, 2.5f) { LineJoin = LineJoin.Round };
        g.DrawLines(halo, pts);
        g.DrawLines(line, pts);
    }

    private void DrawTrail(Graphics g, DroneTrack d)
    {
        if (d.Trail.Count < 2) return;
        var pts = d.Trail.Select(t => ToScreen(t.Lat, t.Lon)).ToArray();
        if (pts.All(p => Math.Abs(p.X) < 30000 && Math.Abs(p.Y) < 30000)) DrawTrailLine(g, pts, ColorFor(d.Number));
    }

    private void DrawDrone(Graphics g, DroneTrack d)
    {
        var p = ToScreen(d.Latitude!.Value, d.Longitude!.Value);
        if (p.X < -100 || p.Y < -100 || p.X > Width + 100 || p.Y > Height + 100) return;
        bool stale = DateTime.UtcNow - d.LastUtc > TimeSpan.FromSeconds(30);
        var color = stale ? Color.FromArgb(120, 120, 120) : ColorFor(d.Number);
        float r = Scaled(d.Number == _selected ? 13 : 11);
        using var fill = new SolidBrush(color);
        using var edge = new Pen(Color.White, Scaled(2));
        if (d.TrackDeg is double track)
        {
            // Pointer in the direction of travel
            double a = (track - 90) * Math.PI / 180;
            PointF At(double ang, double rad) => new(p.X + (float)(Math.Cos(ang) * rad), p.Y + (float)(Math.Sin(ang) * rad));
            PointF[] tip = [At(a, r * 2.1), At(a + 0.75, r * 0.98), At(a - 0.75, r * 0.98)];
            g.DrawPolygon(edge, tip);
            g.FillPolygon(fill, tip);
        }
        g.FillEllipse(fill, p.X - r, p.Y - r, 2 * r, 2 * r);
        g.DrawEllipse(edge, p.X - r, p.Y - r, 2 * r, 2 * r);
        using var font = new Font(Font.FontFamily, 9f, FontStyle.Bold);
        using var center = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center };
        g.DrawString(d.Number.ToString(), font, Brushes.White, p.X, p.Y + 0.5f, center);
        string text = d.Title + (d.HeightM != null ? $", {Units.Length(d.HeightM)} up" : "");
        Label(g, text, p.X, p.Y + r + Scaled(d.TrackDeg is > 100 and < 260 ? 16 : 4), color, true);
    }

    private void Label(Graphics g, string text, float x, float y, Color c, bool centered)
    {
        var size = g.MeasureString(text, Font);
        var box = new RectangleF(centered ? x - size.Width / 2 - 3 : x, y, size.Width + 6, size.Height + 2);
        using var back = new SolidBrush(Color.FromArgb(225, 255, 255, 255));
        using var ink = new SolidBrush(c);
        g.FillRectangle(back, box);
        g.DrawString(text, Font, ink, box.X + 3, box.Y + 1);
    }

    private void DrawButtons(Graphics g)
    {
        using var pen = new Pen(Color.FromArgb(50, 50, 50), Scaled(2));
        using var edge = new Pen(Color.FromArgb(150, 150, 150));
        for (int i = 1; i <= 3; i++)
        {
            var r = ButtonRect(i);
            g.FillRectangle(Brushes.White, r);
            g.DrawRectangle(edge, r);
            int cx = r.X + r.Width / 2, cy = r.Y + r.Height / 2, h = Scaled(6);
            if (i <= 2) g.DrawLine(pen, cx - h, cy, cx + h, cy);
            if (i == 1) g.DrawLine(pen, cx, cy - h, cx, cy + h);
            if (i != 3) continue;
            // Corner marks: fit everything
            foreach (int sx in (int[])[-1, 1])
                foreach (int sy in (int[])[-1, 1])
                    g.DrawLines(pen, [new Point(cx + sx * Scaled(2), cy + sy * Scaled(7)), new Point(cx + sx * Scaled(7), cy + sy * Scaled(7)), new Point(cx + sx * Scaled(7), cy + sy * Scaled(2))]);
        }
    }

    private void DrawFooter(Graphics g)
    {
        var size = g.MeasureString(Attribution, Font);
        _attributionBox = new Rectangle(Width - (int)size.Width - 4, Height - (int)size.Height - 2, (int)size.Width + 4, (int)size.Height + 2);
        using var back = new SolidBrush(Color.FromArgb(215, 255, 255, 255));
        g.FillRectangle(back, _attributionBox);
        g.DrawString(Attribution, Font, Brushes.DimGray, _attributionBox.X + 2, _attributionBox.Y + 1);
        string? hint = PickPosition != null ? "Click your rough location on the map"
            : _tiles.Offline ? "Map server not reachable. Drones are still shown." : null;
        if (hint != null) Label(g, hint, Scaled(44), Scaled(10), Color.FromArgb(40, 40, 40), false);
    }

    protected override void Dispose(bool disposing)
    {
        if (disposing) _tiles.Dispose();
        base.Dispose(disposing);
    }
}
