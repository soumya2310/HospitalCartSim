// HospitalCart.IoT/IoTClient.cs
// Azure IoT Hub integration layer for the hospital cart edge device.
//
// Design: This project defines clean interfaces (IIoTTransport, IFleetManager)
// so the rest of the solution compiles and runs without the Azure SDK.
// In production deploy on NVIDIA Jetson AGX Orin, inject a real transport
// backed by Microsoft.Azure.Devices.Client (add the NuGet reference only in
// the deployment project).  Tests and simulations use the built-in
// ConsoleIoTTransport stub.

using System;
using System.Collections.Generic;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using HospitalCart.Core;

namespace HospitalCart.IoT;

// ── Transport abstraction ─────────────────────────────────────────────────────

/// <summary>
/// Pluggable transport used by CartIoTClient.
/// Production: back this with Microsoft.Azure.Devices.Client.DeviceClient.
/// Simulation / CI: use ConsoleIoTTransport (included below).
/// </summary>
public interface IIoTTransport : IAsyncDisposable
{
    Task ConnectAsync(CancellationToken ct);
    Task SendTelemetryAsync(string jsonPayload, CancellationToken ct);
    Task<string?> ReceiveCommandJsonAsync(CancellationToken ct);
    Task AcknowledgeAsync(CancellationToken ct);
    Task ReportTwinAsync(string key, object value, CancellationToken ct);
}

// ── Console stub transport (no Azure SDK required) ────────────────────────────

/// <summary>
/// Development / CI transport that prints telemetry to stdout and
/// never returns a command. Safe to use in any environment.
/// </summary>
public sealed class ConsoleIoTTransport : IIoTTransport
{
    private readonly string _deviceId;

    public ConsoleIoTTransport(string deviceId) => _deviceId = deviceId;

    public Task ConnectAsync(CancellationToken ct)
    {
        Console.WriteLine($"[IoT-stub] {_deviceId} connected (console transport)");
        return Task.CompletedTask;
    }

    public Task SendTelemetryAsync(string jsonPayload, CancellationToken ct)
    {
        Console.WriteLine($"[IoT-telemetry] {_deviceId}: {jsonPayload[..Math.Min(120, jsonPayload.Length)]}…");
        return Task.CompletedTask;
    }

    public async Task<string?> ReceiveCommandJsonAsync(CancellationToken ct)
    {
        // Simulate 10-second poll with no commands
        await Task.Delay(TimeSpan.FromSeconds(10), ct).ConfigureAwait(false);
        return null;
    }

    public Task AcknowledgeAsync(CancellationToken ct) => Task.CompletedTask;

    public Task ReportTwinAsync(string key, object value, CancellationToken ct)
    {
        Console.WriteLine($"[IoT-twin] {_deviceId}: {key}={JsonSerializer.Serialize(value)}");
        return Task.CompletedTask;
    }

    public ValueTask DisposeAsync() => ValueTask.CompletedTask;
}

// ── Cart IoT client ───────────────────────────────────────────────────────────

/// <summary>
/// Cart-side IoT Hub client. Sends telemetry every 5 s and receives
/// cloud-to-device navigation commands.
/// </summary>
public sealed class CartIoTClient : IAsyncDisposable
{
    private readonly IIoTTransport  _transport;
    private readonly string         _cartId;
    private readonly string         _facilityId;
    private readonly SemaphoreSlim  _posLock = new SemaphoreSlim(1, 1);

    private CartPose    _pose          = new CartPose(3.0, 5.0, 0.0);
    private CartStatus  _status        = CartStatus.Idle;
    private int         _batteryPct    = 100;
    private double      _payloadKg     = 0.0;
    private int         _recoveryCount = 0;

    /// <summary>Raised when a navigation command arrives from the cloud.</summary>
    public event Func<NavCommand, Task>? OnNavCommand;

    public CartIoTClient(IIoTTransport transport, string cartId, string facilityId)
    {
        _transport  = transport;
        _cartId     = cartId;
        _facilityId = facilityId;
    }

    // ── Lifecycle ─────────────────────────────────────────────────────────────

    public async Task StartAsync(CancellationToken ct)
    {
        await _transport.ConnectAsync(ct).ConfigureAwait(false);
        await Task.WhenAll(
            TelemetryLoopAsync(ct),
            ReceiveCommandsLoopAsync(ct)).ConfigureAwait(false);
    }

    // ── Telemetry (5-second interval) ─────────────────────────────────────────

    private async Task TelemetryLoopAsync(CancellationToken ct)
    {
        while (!ct.IsCancellationRequested)
        {
            try
            {
                var telemetry = await BuildTelemetryAsync().ConfigureAwait(false);
                string json   = JsonSerializer.Serialize(telemetry);
                await _transport.SendTelemetryAsync(json, ct).ConfigureAwait(false);
            }
            catch (OperationCanceledException) { break; }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"[IoT] Telemetry error on {_cartId}: {ex.Message}");
            }
            await Task.Delay(TimeSpan.FromSeconds(5), ct).ConfigureAwait(false);
        }
    }

    // ── C2D command loop ──────────────────────────────────────────────────────

    private async Task ReceiveCommandsLoopAsync(CancellationToken ct)
    {
        while (!ct.IsCancellationRequested)
        {
            try
            {
                string? json = await _transport.ReceiveCommandJsonAsync(ct).ConfigureAwait(false);
                if (json == null) continue;

                var cmd = JsonSerializer.Deserialize<NavCommand>(json);
                if (cmd != null && OnNavCommand != null)
                    await OnNavCommand(cmd).ConfigureAwait(false);

                await _transport.AcknowledgeAsync(ct).ConfigureAwait(false);
            }
            catch (OperationCanceledException) { break; }
            catch (Exception ex)
            {
                Console.Error.WriteLine($"[IoT] C2D error on {_cartId}: {ex.Message}");
                await Task.Delay(5_000, ct).ConfigureAwait(false);
            }
        }
    }

    // ── State update (called by navigation stack) ─────────────────────────────

    public async Task UpdatePoseAsync(
        CartPose pose, CartStatus status,
        int batteryPct, double payloadKg, int recoveryCount)
    {
        await _posLock.WaitAsync().ConfigureAwait(false);
        try
        {
            _pose          = pose;
            _status        = status;
            _batteryPct    = batteryPct;
            _payloadKg     = payloadKg;
            _recoveryCount = recoveryCount;
        }
        finally { _posLock.Release(); }
    }

    // ── Twin health report ────────────────────────────────────────────────────

    public async Task ReportHealthAsync(bool navActive, string firmwareVersion,
                                        CancellationToken ct = default)
    {
        await _transport.ReportTwinAsync("navActive",       navActive,       ct).ConfigureAwait(false);
        await _transport.ReportTwinAsync("firmwareVersion", firmwareVersion, ct).ConfigureAwait(false);
        await _transport.ReportTwinAsync("batteryPct",      _batteryPct,    ct).ConfigureAwait(false);
        await _transport.ReportTwinAsync("lastSeenUtcMs",
            DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(), ct).ConfigureAwait(false);
    }

    // ── Build telemetry ───────────────────────────────────────────────────────

    private async Task<CartTelemetry> BuildTelemetryAsync()
    {
        await _posLock.WaitAsync().ConfigureAwait(false);
        try
        {
            return new CartTelemetry
            {
                CartId         = _cartId,
                FacilityId     = _facilityId,
                TimestampUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                PosX           = Math.Round(_pose.X, 3),
                PosY           = Math.Round(_pose.Y, 3),
                HeadingDeg     = Math.Round(_pose.Theta * 180.0 / Math.PI, 1),
                SpeedMs        = Math.Round(_pose.V, 3),
                NavStatus      = _status.ToString().ToUpperInvariant(),
                BatteryPct     = _batteryPct,
                PayloadKg      = Math.Round(_payloadKg, 2),
                ObstacleDistM  = 99.9,   // populated by RPLIDAR scan processor
                RecoveryCount  = _recoveryCount,
                LocErrorM      = 0.0,    // populated by AMCL localisation module
                InferenceMs    = 0.0,    // populated by AI inference pipeline
            };
        }
        finally { _posLock.Release(); }
    }

    public async ValueTask DisposeAsync()
    {
        _posLock.Dispose();
        await _transport.DisposeAsync().ConfigureAwait(false);
    }
}

// ── Fleet manager (cloud side) ────────────────────────────────────────────────

/// <summary>
/// Cloud-side fleet state tracker. Processes incoming telemetry from all
/// carts and routes supply requests to the nearest available cart.
/// </summary>
public sealed class FleetManager
{
    private readonly Dictionary<string, CartFleetEntry> _fleet = new();
    private readonly SemaphoreSlim _lock = new SemaphoreSlim(1, 1);

    // ── Telemetry ingestion ───────────────────────────────────────────────────

    public async Task ProcessTelemetryAsync(CartTelemetry t)
    {
        await _lock.WaitAsync().ConfigureAwait(false);
        try
        {
            if (!_fleet.TryGetValue(t.CartId, out var entry))
            {
                entry = new CartFleetEntry { CartId = t.CartId, FacilityId = t.FacilityId };
                _fleet[t.CartId] = entry;
            }
            entry.LastX         = t.PosX;
            entry.LastY         = t.PosY;
            entry.BatteryPct    = t.BatteryPct;
            entry.LastSeenUtcMs = t.TimestampUtcMs;
            if (Enum.TryParse<CartStatus>(t.NavStatus, true, out var s))
                entry.Status = s;
        }
        finally { _lock.Release(); }
    }

    // ── Fleet snapshot ────────────────────────────────────────────────────────

    public async Task<IReadOnlyList<CartFleetEntry>> GetFleetSnapshotAsync()
    {
        await _lock.WaitAsync().ConfigureAwait(false);
        try { return new List<CartFleetEntry>(_fleet.Values); }
        finally { _lock.Release(); }
    }

    // ── Request routing ───────────────────────────────────────────────────────

    /// <summary>
    /// Returns the cart ID of the nearest idle, charged cart in
    /// <paramref name="facilityId"/>, or null if none is available.
    /// </summary>
    public async Task<string?> RouteRequestAsync(
        string facilityId, double destX, double destY)
    {
        await _lock.WaitAsync().ConfigureAwait(false);
        try
        {
            CartFleetEntry? best     = null;
            double          bestDist = double.MaxValue;
            foreach (var c in _fleet.Values)
            {
                if (c.FacilityId != facilityId) continue;
                if (c.Status     != CartStatus.Idle) continue;
                if (c.BatteryPct  < 20) continue;
                double dx   = c.LastX - destX;
                double dy   = c.LastY - destY;
                double dist = Math.Sqrt(dx * dx + dy * dy);
                if (dist < bestDist) { bestDist = dist; best = c; }
            }
            return best?.CartId;
        }
        finally { _lock.Release(); }
    }
}
