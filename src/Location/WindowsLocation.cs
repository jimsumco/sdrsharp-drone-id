using System;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;

namespace SDRSharp.DroneId.Location;

/// <summary>
/// Reads the position from Windows location services (GPS receiver if there is one, otherwise nearby Wi-Fi).
/// Uses the classic COM interface so that the plugin needs no extra DLLs.
/// </summary>
internal static class WindowsLocation
{
    public static Task<(double Lat, double Lon, double RadiusM)?> ReadAsync(TimeSpan timeout, CancellationToken cancel) =>
        Task.Run<(double, double, double)?>(() =>
        {
            object? com = null;
            try
            {
                var type = Type.GetTypeFromCLSID(new Guid("E5B8E079-EE6D-4E33-A438-C87F2E959254"));
                if (type == null || (com = Activator.CreateInstance(type)) is not ILocation location) return null;
                Guid latLong = typeof(ILatLongReport).GUID;
                location.RequestPermissions(IntPtr.Zero, [latLong], 1, 0);
                // Registering starts the location provider; the position itself is polled below.
                var events = new Events();
                bool registered = location.RegisterForReport(events, ref latLong, 0) >= 0;
                try
                {
                    var until = DateTime.UtcNow + timeout;
                    do
                    {
                        if (location.GetReportStatus(ref latLong, out int status) >= 0 && status is 0 or 2) return null;  // unsupported or denied
                        if (location.GetReport(ref latLong, out var report) >= 0 && report is ILatLongReport p
                            && p.GetLatitude(out double lat) >= 0 && p.GetLongitude(out double lon) >= 0)
                        {
                            if (p.GetErrorRadius(out double radius) < 0) radius = 5000;
                            return (lat, lon, radius);
                        }
                        cancel.ThrowIfCancellationRequested();
                    } while (DateTime.UtcNow < until && !cancel.WaitHandle.WaitOne(500));
                    return null;
                }
                finally { if (registered) location.UnregisterForReport(ref latLong); }
            }
            catch (COMException) { return null; }
            catch (InvalidCastException) { return null; }
            catch (NotImplementedException) { return null; }
            finally { if (com != null) Marshal.ReleaseComObject(com); }
        }, cancel);

    [ComVisible(true)]
    private sealed class Events : ILocationEvents
    {
        public int OnLocationChanged(ref Guid type, IntPtr report) => 0;
        public int OnStatusChanged(ref Guid type, int status) => 0;
    }

    [ComImport, Guid("AB2ECE69-56D9-4F28-B525-DE1B0EE44237"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface ILocation
    {
        [PreserveSig] int RegisterForReport(ILocationEvents events, ref Guid type, uint intervalMs);
        [PreserveSig] int UnregisterForReport(ref Guid type);
        [PreserveSig] int GetReport(ref Guid type, [MarshalAs(UnmanagedType.IUnknown)] out object? report);
        [PreserveSig] int GetReportStatus(ref Guid type, out int status);
        [PreserveSig] int GetReportInterval(ref Guid type, out uint ms);
        [PreserveSig] int SetReportInterval(ref Guid type, uint ms);
        [PreserveSig] int GetDesiredAccuracy(ref Guid type, out int accuracy);
        [PreserveSig] int SetDesiredAccuracy(ref Guid type, int accuracy);
        [PreserveSig] int RequestPermissions(IntPtr parent, [MarshalAs(UnmanagedType.LPArray)] Guid[] types, uint count, int modal);
    }

    [ComImport, Guid("7FED806D-0EF8-4F07-80AC-36A0BEAE3134"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface ILatLongReport
    {
        [PreserveSig] int GetSensorID(out Guid id);
        [PreserveSig] int GetTimestamp(IntPtr systemTime);
        [PreserveSig] int GetValue(IntPtr key, IntPtr value);
        [PreserveSig] int GetLatitude(out double value);
        [PreserveSig] int GetLongitude(out double value);
        [PreserveSig] int GetErrorRadius(out double value);
        [PreserveSig] int GetAltitude(out double value);
        [PreserveSig] int GetAltitudeError(out double value);
    }

    [ComImport, Guid("CAE02BBF-798B-4508-A207-35A7906DC73D"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
    private interface ILocationEvents
    {
        [PreserveSig] int OnLocationChanged(ref Guid type, IntPtr report);
        [PreserveSig] int OnStatusChanged(ref Guid type, int status);
    }
}
