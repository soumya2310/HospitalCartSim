// HospitalCart.Analysis/MonteCarloAnalysis.cs
// Techno-economic and carbon Monte Carlo sensitivity analysis.
// Matches Python sensitivity_analysis.py (seed 20260603, triangular distributions).

using System;
using System.Collections.Generic;
using System.Linq;
using HospitalCart.Core;

namespace HospitalCart.Analysis;

/// <summary>
/// Monte Carlo sensitivity analysis for the hospital cart fleet.
/// Samples triangular distributions for cost, carbon, and CAPEX parameters
/// and computes economic and sustainability statistics.
/// </summary>
public static class MonteCarloAnalysis
{
    private const int    NCarts    = 125;
    private const double RenewRamp = 0.20; // renewable capacity ramp fraction per year

    // ── Entry point ───────────────────────────────────────────────────────────

    /// <summary>Run <paramref name="nDraws"/> Monte Carlo draws and return summary statistics.</summary>
    public static McSummary Run(int nDraws, int seed)
    {
        var rng     = new Random(seed);
        var netSave = new double[nDraws];
        var payback = new double[nDraws];
        var delta   = new double[nDraws];
        var renewYr = new double[nDraws];

        for (int i = 0; i < nDraws; i++)
        {
            var p   = DrawParams(rng);
            var o   = Compute(p);
            netSave[i] = o.NetSaveMo;
            payback[i] = o.PaybackMo;
            delta[i]   = o.CarbonDelta;
            renewYr[i] = o.RenewableYr;
        }

        var nsSorted = netSave.OrderBy(x => x).ToArray();
        var pbFin    = payback.Where(v => v < 1e9).OrderBy(x => x).ToArray();
        var dSorted  = delta.OrderBy(x => x).ToArray();
        var rySorted = renewYr.OrderBy(x => x).ToArray();

        return new McSummary
        {
            NDraws            = nDraws,
            Seed              = seed,
            MeanNetSaveUsd    = Math.Round(netSave.Average(), 2),
            MedianNetSaveUsd  = Math.Round(Percentile(nsSorted, 0.50), 2),
            P10NetSave        = Math.Round(Percentile(nsSorted, 0.10), 2),
            P90NetSave        = Math.Round(Percentile(nsSorted, 0.90), 2),
            PctSavePositive   = Math.Round(netSave.Count(v => v > 0) * 100.0 / nDraws, 1),
            MedianPaybackMo   = pbFin.Length > 0
                                    ? Math.Round(Percentile(pbFin, 0.50), 2)
                                    : 0.0,
            PctPaybackLt6Yr   = Math.Round(payback.Count(v => v < 72) * 100.0 / nDraws, 1),
            MeanCarbonDelta   = Math.Round(delta.Average(), 2),
            MedianCarbonDelta = Math.Round(Percentile(dSorted, 0.50), 2),
            MedianRenewableYr = Math.Round(Percentile(rySorted, 0.50), 2),
        };
    }

    // ── Parameter sampling ────────────────────────────────────────────────────

    private static McParams DrawParams(Random rng) => new McParams
    {
        BomPerCart    = Tri(rng,  3_600.0,  4_141.0,  5_200.0),
        TradCostMo    = Tri(rng, 11_000.0, 14_250.0, 18_000.0),
        LabourFrac    = Tri(rng,     0.75,     0.85,     0.95),
        FleetOpexMo   = Tri(rng,  2_000.0,  2_755.0,  4_500.0),
        AiCarbonTYr   = Tri(rng,      8.0,     13.5,     20.0),
        TradCarbonTYr = Tri(rng,      4.0,      6.0,      9.0),
    };

    // ── Economic and carbon model ─────────────────────────────────────────────

    /// <summary>Compute economic and carbon outputs for a single parameter draw.</summary>
    public static McOutputs Compute(McParams p)
    {
        double labour      = p.TradCostMo * p.LabourFrac;
        double netSave     = labour - p.FleetOpexMo;
        double capex       = p.BomPerCart * NCarts;
        double payback     = netSave > 0.0 ? capex / netSave : double.MaxValue;

        double carbonDelta = p.AiCarbonTYr - p.TradCarbonTYr;

        double renewFrac   = p.AiCarbonTYr > 0.0
            ? Math.Min(1.0, Math.Max(0.0, 1.0 - p.TradCarbonTYr / p.AiCarbonTYr))
            : 0.0;
        double renewYr     = renewFrac / RenewRamp;

        return new McOutputs
        {
            NetSaveMo   = netSave,
            PaybackMo   = payback,
            CarbonDelta = carbonDelta,
            RenewableYr = renewYr,
        };
    }

    // ── Statistical utilities ─────────────────────────────────────────────────

    /// <summary>
    /// Triangular distribution variate via inverse-CDF method.
    /// </summary>
    /// <param name="lo">Lower bound (a)</param>
    /// <param name="mid">Mode (c)</param>
    /// <param name="hi">Upper bound (b)</param>
    public static double Tri(Random rng, double lo, double mid, double hi)
    {
        double range = hi - lo;
        double fc    = (mid - lo) / range;
        double u     = rng.NextDouble();
        return u < fc
            ? lo + Math.Sqrt(u       * range * (mid - lo))
            : hi - Math.Sqrt((1 - u) * range * (hi  - mid));
    }

    private static double Percentile(double[] sorted, double p)
    {
        if (sorted.Length == 0) return 0.0;
        double idx = p * (sorted.Length - 1);
        int    lo  = (int)idx;
        int    hi  = Math.Min(lo + 1, sorted.Length - 1);
        return sorted[lo] + (idx - lo) * (sorted[hi] - sorted[lo]);
    }
}
