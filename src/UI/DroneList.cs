using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;
using SDRSharp.DroneId.Core;

namespace SDRSharp.DroneId.UI;

/// <summary>One card per aircraft. Works at sidebar width as well as in a wide window.</summary>
public sealed class DroneList : ScrollableControl
{
    private IReadOnlyList<DroneTrack> _drones = [];
    private int _selected = -1;
    public string EmptyText = "";
    public Color MutedColor = Color.Gray;
    public event Action<int>? DroneClicked;

    public DroneList()
    {
        SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
        AutoScroll = true;
    }

    private int Scaled(int v) => v * DeviceDpi / 96;
    private int LineHeight => Font.Height + Scaled(3);
    private int CardHeight => LineHeight * 4 + Scaled(14);

    public void SetDrones(IReadOnlyList<DroneTrack> drones, int selected)
    {
        _drones = drones;
        _selected = selected;
        var size = new Size(0, drones.Count * CardHeight);
        if (AutoScrollMinSize != size) AutoScrollMinSize = size;
        Invalidate();
    }

    protected override void OnMouseClick(MouseEventArgs e)
    {
        base.OnMouseClick(e);
        int i = (e.Y - AutoScrollPosition.Y) / CardHeight;
        if (i >= 0 && i < _drones.Count) DroneClicked?.Invoke(_drones[i].Number);
    }

    protected override void OnPaint(PaintEventArgs e)
    {
        var g = e.Graphics;
        g.SmoothingMode = SmoothingMode.AntiAlias;
        const TextFormatFlags flags = TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine;
        int w = ClientSize.Width, pad = Scaled(8);
        if (_drones.Count == 0)
        {
            TextRenderer.DrawText(g, EmptyText, Font, new Rectangle(pad, pad, w - 2 * pad, ClientSize.Height - pad), MutedColor,
                TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
            return;
        }
        using var bold = new Font(Font, FontStyle.Bold);
        for (int i = 0; i < _drones.Count; i++)
        {
            var d = _drones[i];
            int top = i * CardHeight + AutoScrollPosition.Y;
            if (top > ClientSize.Height || top + CardHeight < 0) continue;
            var age = DateTime.UtcNow - d.LastUtc;
            bool stale = age > TimeSpan.FromSeconds(30);
            var ink = stale ? MutedColor : ForeColor;
            if (d.Number == _selected)
            {
                using var hi = new SolidBrush(Color.FromArgb(38, ForeColor));
                g.FillRectangle(hi, 0, top, w, CardHeight);
            }

            int badge = Scaled(20), y = top + Scaled(7), x = pad + badge + Scaled(8);
            using (var fill = new SolidBrush(stale ? Color.Gray : MapView.ColorFor(d.Number)))
                g.FillEllipse(fill, pad, y, badge, badge);
            TextRenderer.DrawText(g, d.Number.ToString(), bold, new Rectangle(pad, y, badge, badge), Color.White,
                TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPadding);

            // Signal: four bars from SNR, plus the measured level
            string level = $"{d.SignalDbfs:0} dBFS";
            int levelW = TextRenderer.MeasureText(g, level, Font).Width, barsW = Scaled(22);
            int right = w - pad;
            TextRenderer.DrawText(g, level, Font, new Rectangle(right - levelW, y, levelW, LineHeight), ink, flags);
            int bars = stale ? 0 : d.SnrDb >= 25 ? 4 : d.SnrDb >= 15 ? 3 : d.SnrDb >= 7 ? 2 : 1;
            for (int b = 0; b < 4; b++)
            {
                int h = Scaled(4 + 3 * b), bx = right - levelW - barsW + b * Scaled(5);
                using var bar = new SolidBrush(b < bars ? ink : Color.FromArgb(60, ink));
                g.FillRectangle(bar, bx, y + Scaled(14) - h, Scaled(4), h);
            }
            TextRenderer.DrawText(g, d.Title, bold, new Rectangle(x, y, right - levelW - barsW - x - Scaled(4), LineHeight), ink, flags);

            y += LineHeight;
            string travel = d.TrackDeg is double t ? $"Heading {Units.Direction(t)} at {Units.Speed(d.SpeedMps)}"
                : d.Airborne == false ? "On the ground" : d.SpeedMps != null ? "Hovering" : "Direction not received yet";
            if (d.VerticalMps is > 0.5) travel += ", climbing"; else if (d.VerticalMps is < -0.5) travel += ", descending";
            TextRenderer.DrawText(g, travel, Font, new Rectangle(x, y, right - x, LineHeight), ink, flags);

            y += LineHeight;
            string alt = d.HeightM != null ? $"{Units.Length(d.HeightM)} above {(d.Note?.StartsWith("Height is above ground", StringComparison.Ordinal) == true ? "ground" : "take-off")}" : "";
            if (d.AltitudeM != null) alt += (alt.Length > 0 ? ", " : "") + $"altitude {Units.Length(d.AltitudeM)} ({d.AltitudeReference})";
            TextRenderer.DrawText(g, alt.Length > 0 ? alt : d.Note ?? "Altitude not received yet", Font, new Rectangle(x, y, right - x, LineHeight), ink, flags);

            y += LineHeight;
            string where = d.Latitude != null ? $"{d.Latitude:0.0000}, {d.Longitude:0.0000}" : "No GPS position yet";
            TextRenderer.DrawText(g, $"{Units.Age(age)} · {where} · {d.Serial ?? "no serial yet"} · {d.Source}", Font,
                new Rectangle(x, y, right - x, LineHeight), MutedColor, flags);

            using var line = new Pen(Color.FromArgb(50, ForeColor));
            g.DrawLine(line, 0, top + CardHeight - 1, w, top + CardHeight - 1);
        }
    }
}
