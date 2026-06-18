// HospitalCart.Infrastructure/Program.cs
// CLI host for navigation simulation, Monte Carlo analysis, and telemetry dataset generation.
//
// Build:
//   dotnet build HospitalCartSim.sln -c Release
//
// Run modes:
//   dotnet run --project src/Infrastructure -- --mode all    --trials 200 --draws 100000
//   dotnet run --project src/Infrastructure -- --mode sim    --layout A   --trials 50
//   dotnet run --project src/Infrastructure -- --mode mc     --draws 50000
//   dotnet run --project src/Infrastructure -- --mode data   --out results/
//   dotnet run --project src/Infrastructure -- --mode iot    (demo fleet manager)

using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.Json;
using System.Threading;
using System.Threading.Tasks;
using HospitalCart.Analysis;
using HospitalCart.Core;
using HospitalCart.IoT;
using HospitalCart.Navigation;

// ── Parse CLI arguments ───────────────────────────────────────────────────────

string mode   = GetArg(args, "--mode",    "all");
int    trials = int.Parse(GetArg(args, "--trials", "200"));
int    draws  = int.Parse(GetArg(args, "--draws",  "100000"));
int    seed   = int.Parse(GetArg(args, "--seed",   "20260603"));
string outDir = GetArg(args, "--out",    "results_csharp");
string layout = GetArg(args, "--layout", "all");

Directory.CreateDirectory(outDir);

PrintBanner(mode, seed, outDir);

// ── Navigation simulation ─────────────────────────────────────────────────────

if (mode is "all" or "sim")
{
    Console.WriteLine("[1] Navigation Simulation");

    var rng = new Random(seed);

    var selectedLayouts = layout.ToUpperInvariant() == "ALL"
        ? LayoutConfig.All
        : Array.FindAll(LayoutConfig.All, l =>
              string.Equals(l.Key, layout, StringComparison.OrdinalIgnoreCase));

    if (selectedLayouts.Length == 0)
    {
        Console.Error.WriteLine($"  ERROR: Unknown layout '{layout}'. Valid: A, B, C, all");
        Environment.Exit(1);
    }

    var allResults = new List<TrialResult>();

    foreach (var lc in selectedLayouts)
    {
        Console.Write($"  Layout {lc.Key} ({lc.Name}, {lc.WidthM:F0}×{lc.HeightM:F0} m) ... ");
        var world = WorldBuilder.Build(lc);

        int succ = 0, t = 1;
        while (t <= trials)
        {
            var result = KinematicSimulator.RunTrial(t, lc, world, rng);
            if (result == null) continue;   // rare: no valid start/goal pair
            allResults.Add(result);
            if (result.Success) succ++;
            t++;
        }
        Console.WriteLine($"{succ}/{trials}  ({100.0 * succ / trials:F1}%)");
    }

    string navCsvPath  = Path.Combine(outDir, "nav_results_csharp.csv");
    string navJsonPath = Path.Combine(outDir, "nav_results_csharp.json");

    await WriteCsvAsync(navCsvPath, allResults).ConfigureAwait(false);
    await WriteJsonAsync(navJsonPath, BuildNavSummary(allResults, selectedLayouts))
        .ConfigureAwait(false);

    PrintNavTable(allResults, selectedLayouts);
}

// ── Monte Carlo ───────────────────────────────────────────────────────────────

if (mode is "all" or "mc")
{
    Console.WriteLine($"\n[2] Monte Carlo Sensitivity  ({draws:N0} draws, seed {seed})");
    var    summary = MonteCarloAnalysis.Run(draws, seed);
    string mcPath  = Path.Combine(outDir, "sensitivity_csharp.json");
    await WriteJsonAsync(mcPath, summary).ConfigureAwait(false);
    PrintMcTable(summary);
}

// ── IoT telemetry dataset ─────────────────────────────────────────────────────

if (mode is "all" or "data")
{
    Console.WriteLine("\n[3] IoT Telemetry Dataset");
    string telPath = Path.Combine(outDir, "telemetry_sample_csharp.csv");
    await GenerateTelemetryAsync(telPath, seed).ConfigureAwait(false);
}

// ── IoT fleet demo ────────────────────────────────────────────────────────────

if (mode is "iot")
{
    Console.WriteLine("\n[4] IoT Fleet Demo (30-second console transport)");
    await RunIoTDemoAsync().ConfigureAwait(false);
}

Console.WriteLine($"\n✓ All outputs saved in: {Path.GetFullPath(outDir)}/");

// ── IoT demo ──────────────────────────────────────────────────────────────────

static async Task RunIoTDemoAsync()
{
    var fleet   = new FleetManager();
    using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(30));

    // Seed fleet manager with some synthetic telemetry
    var rng = new Random(42);
    for (int i = 1; i <= 5; i++)
    {
        await fleet.ProcessTelemetryAsync(new CartTelemetry
        {
            CartId         = $"CART-{i:D3}",
            FacilityId     = "FAC-01",
            TimestampUtcMs = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
            PosX           = 5.0 + rng.NextDouble() * 40,
            PosY           = 2.0 + rng.NextDouble() * 25,
            NavStatus      = "IDLE",
            BatteryPct     = 60 + rng.Next(40),
        }).ConfigureAwait(false);
    }

    // Start a single cart client (stub transport — no Azure SDK needed)
    var transport = new ConsoleIoTTransport("CART-001");
    await using var client = new CartIoTClient(transport, "CART-001", "FAC-01");

    client.OnNavCommand += async cmd =>
    {
        Console.WriteLine($"[Demo] Received command: {cmd.CommandType} → ({cmd.GoalX:F1},{cmd.GoalY:F1})");
        await Task.CompletedTask.ConfigureAwait(false);
    };

    var snapshot = await fleet.GetFleetSnapshotAsync().ConfigureAwait(false);
    Console.WriteLine($"  Fleet size: {snapshot.Count} carts");

    string? routed = await fleet.RouteRequestAsync("FAC-01", 20.0, 10.0).ConfigureAwait(false);
    Console.WriteLine($"  Routed supply request to: {routed ?? "none available"}");

    try
    {
        await client.StartAsync(cts.Token).ConfigureAwait(false);
    }
    catch (OperationCanceledException)
    {
        Console.WriteLine("  IoT demo complete.");
    }
}

// ── CSV / JSON helpers ────────────────────────────────────────────────────────

static async Task WriteCsvAsync(string path, List<TrialResult> results)
{
    var sb = new StringBuilder();
    sb.AppendLine("trial,layout,success,time_s,path_len_m,straight_m," +
                  "recovery_count,collision_count,localization_error_m,result_code,planning_ms");
    foreach (var r in results)
        sb.AppendLine(
            $"{r.Trial},{r.Layout},{(r.Success ? 1 : 0)},{r.TimeS}," +
            $"{r.PathLenM},{r.StraightM},{r.RecoveryCount},{r.CollisionCount}," +
            $"{r.LocalizationErrorM},{r.ResultCode},{r.PlanningMs}");
    await File.WriteAllTextAsync(path, sb.ToString()).ConfigureAwait(false);
    Console.WriteLine($"  CSV  → {path}");
}

static async Task WriteJsonAsync(string path, object obj)
{
    var opts = new JsonSerializerOptions { WriteIndented = true };
    await File.WriteAllTextAsync(path, JsonSerializer.Serialize(obj, opts))
              .ConfigureAwait(false);
    Console.WriteLine($"  JSON → {path}");
}

// ── Telemetry dataset generator ───────────────────────────────────────────────

static async Task GenerateTelemetryAsync(string path, int seed)
{
    var    rng      = new Random(seed);
    var    sb       = new StringBuilder();
    long   baseTs   = 1_748_736_000_000L;  // 2025-06-01 00:00:00 UTC
    string[] statuses = { "IDLE", "NAVIGATING", "NAVIGATING", "NAVIGATING", "RECOVERY" };

    sb.AppendLine("cart_id,facility_id,timestamp_utc_ms,x_m,y_m,heading_deg," +
                  "speed_ms,nav_status,battery_pct,payload_kg,obstacle_dist_m,recovery_count");

    for (int cart = 1; cart <= 125; cart++)
    {
        int fac = (cart - 1) / 16 + 1;
        for (int hr = 0; hr < 24; hr++)
        {
            long ts = baseTs + hr * 3_600_000L;
            sb.AppendLine(
                $"CART-{cart:D3},FAC-{fac:D2},{ts}," +
                $"{5.0  + rng.NextDouble() * 40:F2}," +
                $"{2.0  + rng.NextDouble() * 25:F2}," +
                $"{rng.NextDouble() * 360:F1}," +
                $"{rng.NextDouble() * 0.5:F3}," +
                $"{statuses[rng.Next(statuses.Length)]}," +
                $"{60 + rng.Next(40)}," +
                $"{rng.NextDouble() * 15:F1}," +
                $"{0.3 + rng.NextDouble() * 5:F2}," +
                $"{rng.Next(4)}");
        }
    }

    await File.WriteAllTextAsync(path, sb.ToString()).ConfigureAwait(false);
    Console.WriteLine($"  CSV  → {path}  (125 carts × 24 hr = 3,000 rows)");
}

// ── Summary builders ──────────────────────────────────────────────────────────

static object BuildNavSummary(List<TrialResult> all, LayoutConfig[] layouts)
{
    var perLayout = new List<object>();
    foreach (var lc in layouts)
    {
        var sub  = all.Where(r => r.Layout == lc.Key).ToList();
        var succ = sub.Where(r => r.Success).ToList();
        double sr = sub.Count  > 0 ? (double)succ.Count / sub.Count : 0.0;
        double cf = succ.Count > 0
            ? (double)succ.Count(r => r.CollisionCount == 0) / succ.Count : 0.0;

        perLayout.Add(new
        {
            layout       = lc.Key,
            name         = lc.Name,
            n_trials     = sub.Count,
            n_success    = succ.Count,
            success_rate = Math.Round(sr, 4),
            cf_rate      = Math.Round(cf, 4),
            time_s_p50   = succ.Count > 0 ? Math.Round(Median(succ.Select(r => r.TimeS)),    2) : 0.0,
            path_m_p50   = succ.Count > 0 ? Math.Round(Median(succ.Select(r => r.PathLenM)), 3) : 0.0,
        });
    }

    var allSucc = all.Where(r => r.Success).ToList();
    return new
    {
        seed            = 20260603,
        n_trials        = all.Count,
        overall_success = all.Count > 0
            ? Math.Round((double)allSucc.Count / all.Count, 4) : 0.0,
        time_s_mean     = allSucc.Count > 0
            ? Math.Round(allSucc.Average(r => r.TimeS), 2) : 0.0,
        per_layout      = perLayout,
        trials          = all,
    };
}

// ── Console table printers ────────────────────────────────────────────────────

static void PrintBanner(string mode, int seed, string outDir)
{
    Console.WriteLine("╔══════════════════════════════════════════════════════╗");
    Console.WriteLine("║   Hospital Supply Cart Simulation  (C# / .NET 8)    ║");
    Console.WriteLine("╚══════════════════════════════════════════════════════╝");
    Console.WriteLine($"  Mode   : {mode}");
    Console.WriteLine($"  Seed   : {seed}");
    Console.WriteLine($"  Output : {outDir}/");
    Console.WriteLine();
}

static void PrintNavTable(List<TrialResult> all, LayoutConfig[] layouts)
{
    Console.WriteLine();
    Console.WriteLine("  ┌─────────┬──────┬────────┬──────────┬───────────┬───────────┐");
    Console.WriteLine("  │ Layout  │   N  │  Succ% │  CFree%  │ Time-p50s │ Path-p50m │");
    Console.WriteLine("  ├─────────┼──────┼────────┼──────────┼───────────┼───────────┤");

    foreach (var lc in layouts)
    {
        var sub  = all.Where(r => r.Layout == lc.Key).ToList();
        if (sub.Count == 0) continue;
        var succ = sub.Where(r => r.Success).ToList();
        double sr   = sub.Count  > 0 ? 100.0 * succ.Count / sub.Count : 0.0;
        double cf   = succ.Count > 0
            ? 100.0 * succ.Count(r => r.CollisionCount == 0) / succ.Count : 0.0;
        double tMed = succ.Count > 0 ? Median(succ.Select(r => r.TimeS))    : 0.0;
        double pMed = succ.Count > 0 ? Median(succ.Select(r => r.PathLenM)) : 0.0;
        Console.WriteLine(
            $"  │ {lc.Key,-7} │ {sub.Count,4} │ {sr,5:F1}% │ {cf,7:F1}%  │ {tMed,9:F1} │ {pMed,9:F2} │");
    }

    int tot = all.Count(r => r.Success);
    double overallSr = all.Count > 0 ? 100.0 * tot / all.Count : 0.0;
    Console.WriteLine("  ├─────────┼──────┼────────┼──────────┼───────────┼───────────┤");
    Console.WriteLine(
        $"  │ Overall │ {all.Count,4} │ {overallSr,5:F1}% │          │           │           │");
    Console.WriteLine("  └─────────┴──────┴────────┴──────────┴───────────┴───────────┘");
}

static void PrintMcTable(McSummary mc)
{
    Console.WriteLine();
    Console.WriteLine(
        $"  Monthly net saving  mean={mc.MeanNetSaveUsd:N0}  " +
        $"median={mc.MedianNetSaveUsd:N0}  " +
        $"[P10={mc.P10NetSave:N0}, P90={mc.P90NetSave:N0}]");
    Console.WriteLine($"  P(saving > 0)       = {mc.PctSavePositive:F1}%");
    Console.WriteLine($"  Payback (months)      median = {mc.MedianPaybackMo:F1}");
    Console.WriteLine($"  P(payback ≤ 6 yr)   = {mc.PctPaybackLt6Yr:F1}%");
    Console.WriteLine(
        $"  Carbon delta          mean = {mc.MeanCarbonDelta:F2} t  " +
        $"median = {mc.MedianCarbonDelta:F2} t CO2e/yr");
    Console.WriteLine($"  Renewable breakeven   median = {mc.MedianRenewableYr:F2} yr");
}

// ── Utilities ─────────────────────────────────────────────────────────────────

static string GetArg(string[] a, string flag, string def)
{
    for (int i = 0; i < a.Length - 1; i++)
        if (a[i] == flag) return a[i + 1];
    return def;
}

static double Median(IEnumerable<double> values)
{
    var sorted = values.OrderBy(x => x).ToList();
    if (sorted.Count == 0) return 0.0;
    int mid = sorted.Count / 2;
    return sorted.Count % 2 == 0
        ? (sorted[mid - 1] + sorted[mid]) * 0.5
        : sorted[mid];
}
