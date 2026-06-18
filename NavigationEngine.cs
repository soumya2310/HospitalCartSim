// HospitalCart.Navigation/NavigationEngine.cs
// A* path planner, occupancy grid, hospital world builder,
// and differential-drive kinematic cart simulator.
// Algorithms match Python kinematic_nav_sim.py exactly.

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using HospitalCart.Core;

namespace HospitalCart.Navigation;

// ── Grid cell ─────────────────────────────────────────────────────────────────

/// <summary>Immutable (row, col) cell on the occupancy grid.</summary>
public readonly struct Cell : IEquatable<Cell>
{
    public readonly int Row;
    public readonly int Col;

    public Cell(int row, int col) { Row = row; Col = col; }

    public bool Equals(Cell other)              => Row == other.Row && Col == other.Col;
    public override bool Equals(object? obj)    => obj is Cell c && Equals(c);
    public override int  GetHashCode()          => HashCode.Combine(Row, Col);
    public static bool operator ==(Cell a, Cell b) => a.Equals(b);
    public static bool operator !=(Cell a, Cell b) => !a.Equals(b);
    public override string ToString()           => $"({Row},{Col})";
}

// ── Occupancy grid ────────────────────────────────────────────────────────────

/// <summary>Read-only 2-D occupancy grid. Zero = free, non-zero = obstacle.</summary>
public sealed class OccupancyGrid
{
    private readonly byte[,] _data;
    public int Rows { get; }
    public int Cols { get; }

    public OccupancyGrid(byte[,] data)
    {
        _data = data;
        Rows  = data.GetLength(0);
        Cols  = data.GetLength(1);
    }

    public bool IsBlocked(int r, int c) => _data[r, c] != 0;
    public bool InBounds(int r, int c)  => r >= 0 && r < Rows && c >= 0 && c < Cols;
}

// ── World ─────────────────────────────────────────────────────────────────────

/// <summary>Hospital floor world: raw map, inflation-padded map, and free-cell list.</summary>
public sealed class World
{
    public OccupancyGrid Raw      { get; }
    public OccupancyGrid Inflated { get; }
    public List<Cell>    Free     { get; }
    public int Rows => Inflated.Rows;
    public int Cols => Inflated.Cols;

    public World(byte[,] raw, byte[,] inflated)
    {
        Raw      = new OccupancyGrid(raw);
        Inflated = new OccupancyGrid(inflated);
        Free     = new List<Cell>(inflated.GetLength(0) * inflated.GetLength(1) / 2);
        int ny = inflated.GetLength(0), nx = inflated.GetLength(1);
        for (int r = 0; r < ny; r++)
            for (int c = 0; c < nx; c++)
                if (inflated[r, c] == 0)
                    Free.Add(new Cell(r, c));
    }
}

// ── World builder ─────────────────────────────────────────────────────────────

/// <summary>Builds occupancy grids for each hospital layout scenario.</summary>
public static class WorldBuilder
{
    public  const double Res       = 0.10;   // metres per grid cell
    private const double InflationR = 0.30;  // robot inflation radius metres
    private static readonly int InflC = (int)Math.Ceiling(InflationR / Res); // = 3

    /// <summary>Build a World for the given layout configuration.</summary>
    public static World Build(LayoutConfig layout)
    {
        int nx = (int)(layout.WidthM  / Res);
        int ny = (int)(layout.HeightM / Res);
        var occ = new byte[ny, nx];

        // Perimeter walls
        for (int c = 0; c < nx; c++) { occ[0, c] = 1; occ[ny - 1, c] = 1; }
        for (int r = 0; r < ny; r++) { occ[r, 0] = 1; occ[r, nx - 1] = 1; }

        // Interior room walls with door openings on both sides of corridor
        int cy = ny / 2;
        int ch = Math.Max(2, (int)(1.5 / Res));
        int rw = Math.Max((int)(3.5 / Res), 15);
        int wt = Math.Max(1, (int)(0.15 / Res));
        int dw = Math.Max((int)(1.4 / Res), 8);

        foreach (int side in new[] { -1, 1 })
        {
            int rwall = cy + side * ch;
            int rext  = side == -1 ? 1 : ny - 2;
            int r0    = Math.Min(rwall, rext);
            int r1    = Math.Max(rwall, rext);

            for (int x = wt; x + rw < nx - wt - 1; x += rw + wt)
            {
                // Vertical side walls
                for (int r = r0; r <= r1; r++)
                {
                    occ[r, x]      = 1;
                    occ[r, x + rw] = 1;
                }
                // Horizontal top/bottom of room
                for (int c = x; c <= x + rw && c < nx; c++)
                {
                    occ[rext,  c] = 1;
                    occ[rwall, c] = 1;
                }
                // Door opening in corridor wall
                int dx0 = x + (rw - dw) / 2;
                for (int c = dx0; c < dx0 + dw && c < nx; c++)
                    occ[rwall, c] = 0;
            }
        }

        var infl = Inflate(occ, ny, nx, InflC);
        return new World(occ, infl);
    }

    private static byte[,] Inflate(byte[,] src, int ny, int nx, int radius)
    {
        var dst = new byte[ny, nx];
        for (int row = 0; row < ny; row++)
        {
            for (int col = 0; col < nx; col++)
            {
                if (src[row, col] == 0) continue;
                for (int dr = -radius; dr <= radius; dr++)
                {
                    for (int dc = -radius; dc <= radius; dc++)
                    {
                        int nr = row + dr, nc = col + dc;
                        if (nr >= 0 && nr < ny && nc >= 0 && nc < nx)
                            dst[nr, nc] = 1;
                    }
                }
            }
        }
        return dst;
    }
}

// ── A* planner ────────────────────────────────────────────────────────────────

/// <summary>8-connected A* path planner on an OccupancyGrid.</summary>
public static class AStarPlanner
{
    // 4 cardinal + 4 diagonal moves with exact costs
    private static readonly (int dr, int dc, double cost)[] Moves =
    {
        (-1,  0, 1.0),
        ( 1,  0, 1.0),
        ( 0, -1, 1.0),
        ( 0,  1, 1.0),
        (-1, -1, 1.41421356237),
        (-1,  1, 1.41421356237),
        ( 1, -1, 1.41421356237),
        ( 1,  1, 1.41421356237),
    };

    /// <summary>
    /// Returns cell path from start to goal (inclusive), or null if unreachable.
    /// </summary>
    public static List<Cell>? FindPath(OccupancyGrid grid, Cell start, Cell goal)
    {
        if (!grid.InBounds(start.Row, start.Col) || grid.IsBlocked(start.Row, start.Col))
            return null;
        if (!grid.InBounds(goal.Row, goal.Col) || grid.IsBlocked(goal.Row, goal.Col))
            return null;
        if (start == goal)
            return new List<Cell> { start };

        int R = grid.Rows, C = grid.Cols;

        // g-score array
        var g = new double[R, C];
        for (int r = 0; r < R; r++)
            for (int c = 0; c < C; c++)
                g[r, c] = double.MaxValue;
        g[start.Row, start.Col] = 0.0;

        // Parent tracking
        var came = new Dictionary<Cell, Cell>();

        // Priority queue: (fScore, tieBreaker, cell)
        var pq = new SortedSet<(double f, int id, Cell cell)>(
            Comparer<(double f, int id, Cell cell)>.Create(
                (a, b) =>
                {
                    int cmp = a.f.CompareTo(b.f);
                    if (cmp != 0) return cmp;
                    return a.id.CompareTo(b.id);
                }));

        int seq = 0;
        pq.Add((H(start, goal), seq++, start));

        while (pq.Count > 0)
        {
            var min = pq.Min;
            pq.Remove(min);
            var cur = min.cell;

            if (cur == goal)
                return ReconstructPath(came, start, goal);

            double curG = g[cur.Row, cur.Col];

            foreach (var move in Moves)
            {
                int nr = cur.Row + move.dr;
                int nc = cur.Col + move.dc;
                if (!grid.InBounds(nr, nc) || grid.IsBlocked(nr, nc)) continue;

                double tentG = curG + move.cost;
                if (tentG < g[nr, nc])
                {
                    g[nr, nc] = tentG;
                    var nb = new Cell(nr, nc);
                    came[nb] = cur;
                    pq.Add((tentG + H(nb, goal), seq++, nb));
                }
            }
        }

        return null; // no path
    }

    /// <summary>Total path length in metres.</summary>
    public static double PathLengthMetres(List<Cell> path)
    {
        double len = 0.0;
        for (int i = 1; i < path.Count; i++)
        {
            double dr = path[i].Row - path[i - 1].Row;
            double dc = path[i].Col - path[i - 1].Col;
            len += Math.Sqrt(dr * dr + dc * dc) * WorldBuilder.Res;
        }
        return len;
    }

    private static List<Cell> ReconstructPath(Dictionary<Cell, Cell> came, Cell start, Cell goal)
    {
        var path = new List<Cell>();
        var cur  = goal;
        while (cur != start)
        {
            path.Add(cur);
            cur = came[cur];
        }
        path.Add(start);
        path.Reverse();
        return path;
    }

    private static double H(Cell a, Cell b)
    {
        double dr = a.Row - b.Row, dc = a.Col - b.Col;
        return Math.Sqrt(dr * dr + dc * dc); // Euclidean heuristic
    }
}

// ── Human walker ──────────────────────────────────────────────────────────────

/// <summary>Simple random-walk human obstacle agent.</summary>
internal sealed class HumanWalker
{
    public double Y     { get; set; }
    public double X     { get; set; }
    public double Theta { get; set; }

    public HumanWalker(double y, double x, double theta)
    { Y = y; X = x; Theta = theta; }
}

// ── Kinematic simulator ───────────────────────────────────────────────────────

/// <summary>
/// Runs single-cart navigation trials using differential-drive kinematics,
/// pure-pursuit control, and A* replanning on recovery.
/// Parameters match Python kinematic_nav_sim.py exactly.
/// </summary>
public static class KinematicSimulator
{
    // Tuned constants — match Python script
    private const double VMax         = 0.50;   // m/s max linear
    private const double OmegaMax     = 1.00;   // rad/s max angular
    private const double GoalTolM     = 0.35;   // goal-reached tolerance (m)
    private const double TimeoutS     = 240.0;  // per-trial timeout (s)
    private const double Dt           = 0.20;   // simulation timestep (s)
    private const int    MaxRecoveries = 3;
    private const int    StuckSteps   = 40;     // steps before stuck declared
    private const double StuckMinM    = 0.15;   // min displacement to not be stuck (m)
    private const int    NHumans      = 5;
    private const double HumanV       = 1.0;    // human walking speed (m/s)
    private const double HumanBlockM  = 0.70;   // blocking radius (m)
    private const double LookaheadM   = 0.80;   // pure-pursuit lookahead (m)
    private const double MinDist      = 5.0;    // minimum start-goal distance (m)

    /// <summary>
    /// Run one navigation trial. Returns null only if no valid start/goal can be sampled.
    /// </summary>
    public static TrialResult? RunTrial(int idx, LayoutConfig layout, World world, Random rng)
    {
        var free = world.Free;
        if (free.Count < 2) return null;

        Cell start = default, goal = default;
        double straight = 0.0;
        bool found = false;

        for (int attempt = 0; attempt < 60; attempt++)
        {
            int i = rng.Next(free.Count);
            int j = rng.Next(free.Count);
            if (i == j) continue;
            start = free[i];
            goal  = free[j];
            double dy = (goal.Row - start.Row) * WorldBuilder.Res;
            double dx = (goal.Col - start.Col) * WorldBuilder.Res;
            straight = Math.Sqrt(dy * dy + dx * dx);
            if (straight >= MinDist) { found = true; break; }
        }
        if (!found) return null;

        // A* planning
        var sw = Stopwatch.StartNew();
        var path = AStarPlanner.FindPath(world.Inflated, start, goal);
        sw.Stop();
        double planMs = sw.Elapsed.TotalMilliseconds;

        if (path == null)
        {
            return new TrialResult
            {
                Trial = idx, Layout = layout.Key, Success = false,
                TimeS = 0.0, PathLenM = 0.0, StraightM = Round3(straight),
                RecoveryCount = 0, CollisionCount = 0,
                LocalizationErrorM = 0.0, ResultCode = "NO_PATH",
                PlanningMs = Round2(planMs)
            };
        }

        var waypoints = Subsample(path);

        double goalY = goal.Row * WorldBuilder.Res;
        double goalX = goal.Col * WorldBuilder.Res;

        var state = new CartPose(
            start.Col * WorldBuilder.Res + Gauss(rng, 0.03),
            start.Row * WorldBuilder.Res + Gauss(rng, 0.03),
            rng.NextDouble() * 2.0 * Math.PI - Math.PI);

        var humans = InitHumans(free, rng);

        double simT = 0.0, arcLen = 0.0, distTravelled = 0.0;
        int    nRec = 0, nColl = 0, wpBase = 0, stuckCnt = 0;
        double prevY = state.Y, prevX = state.X;
        string code  = "TIMEOUT";

        while (simT < TimeoutS)
        {
            // Check goal
            if (Dist2D(state.Y, state.X, goalY, goalX) <= GoalTolM)
            { code = "SUCCEEDED"; break; }

            // Human blocking / collision
            bool blocked = false;
            foreach (var h in humans)
            {
                double dh = Dist2D(state.Y, state.X, h.Y, h.X);
                if (dh < 0.25) nColl++;
                if (dh < HumanBlockM)
                {
                    simT   += 1.5 + rng.NextDouble() * 1.5;
                    blocked = true;
                    break;
                }
            }

            if (!blocked)
            {
                // Pure-pursuit control
                GetControlCmd(state, waypoints, wpBase,
                              out double vCmd, out double wCmd, out int nearAdv);
                wpBase = Math.Min(wpBase + nearAdv, waypoints.Count - 1);

                double oldY = state.Y, oldX = state.X;
                double noise = 0.012 + 0.005 * distTravelled / 10.0;
                StepState(state, vCmd, wCmd, rng, noise, Dt);

                double stepD = Dist2D(state.Y, state.X, oldY, oldX);
                arcLen        += stepD;
                distTravelled += stepD;

                double movedSince = Dist2D(state.Y, state.X, prevY, prevX);
                if (movedSince < StuckMinM)
                {
                    stuckCnt++;
                }
                else
                {
                    stuckCnt = 0;
                    prevY = state.Y;
                    prevX = state.X;
                }

                // Stuck recovery with replan
                if (stuckCnt >= StuckSteps)
                {
                    if (nRec >= MaxRecoveries) { code = "RECOVERY_LIMIT"; break; }
                    nRec++;
                    double spin = Math.PI + Gauss(rng, 0.3);
                    state.Theta += spin;
                    simT += Math.Abs(spin) / OmegaMax;
                    state.Y -= 0.4 * Math.Sin(state.Theta);
                    state.X -= 0.4 * Math.Cos(state.Theta);
                    simT += 0.4 / (VMax * 0.5);

                    int recRow = Clamp((int)(state.Y / WorldBuilder.Res), 0, world.Rows - 1);
                    int recCol = Clamp((int)(state.X / WorldBuilder.Res), 0, world.Cols - 1);
                    if (!world.Inflated.IsBlocked(recRow, recCol))
                    {
                        var newPath = AStarPlanner.FindPath(
                            world.Inflated, new Cell(recRow, recCol), goal);
                        if (newPath != null) { waypoints = Subsample(newPath); wpBase = 0; }
                    }
                    stuckCnt = 0;
                    prevY = state.Y; prevX = state.X;
                }
            }

            StepHumans(humans, world.Raw, rng);
            simT += Dt;
        }

        // Final goal check
        if (Dist2D(state.Y, state.X, goalY, goalX) <= GoalTolM)
            code = "SUCCEEDED";

        double sigma = Math.Min(0.12, 0.012 + 0.008 * distTravelled / 10.0);
        double locErr = Math.Abs(Gauss(rng, sigma));

        return new TrialResult
        {
            Trial              = idx,
            Layout             = layout.Key,
            Success            = code == "SUCCEEDED",
            TimeS              = Round2(simT),
            PathLenM           = Round3(arcLen),
            StraightM          = Round3(straight),
            RecoveryCount      = nRec,
            CollisionCount     = nColl,
            LocalizationErrorM = Round4(locErr),
            ResultCode         = code,
            PlanningMs         = Round2(planMs),
        };
    }

    // ── Helpers ───────────────────────────────────────────────────────────────

    private static List<double[]> Subsample(List<Cell> path)
    {
        int step = Math.Max(1, path.Count / 50);
        var wps  = new List<double[]>();
        for (int i = 0; i < path.Count; i += step)
            wps.Add(new[] { path[i].Row * WorldBuilder.Res, path[i].Col * WorldBuilder.Res });

        var last   = path[path.Count - 1];
        var lastWp = new[] { last.Row * WorldBuilder.Res, last.Col * WorldBuilder.Res };
        if (wps.Count == 0
            || wps[wps.Count - 1][0] != lastWp[0]
            || wps[wps.Count - 1][1] != lastWp[1])
            wps.Add(lastWp);
        return wps;
    }

    private static void GetControlCmd(
        CartPose state, List<double[]> wps, int wpBase,
        out double vCmd, out double wCmd, out int nearAdv)
    {
        if (wps.Count == 0) { vCmd = 0; wCmd = 0; nearAdv = 0; return; }

        double posY = state.Y, posX = state.X;
        nearAdv = 0;
        double minD = double.MaxValue;
        for (int i = wpBase; i < wps.Count; i++)
        {
            double d = Dist2D(posY, posX, wps[i][0], wps[i][1]);
            if (d < minD) { minD = d; nearAdv = i - wpBase; }
        }

        // Choose lookahead waypoint
        double laY = wps[wps.Count - 1][0], laX = wps[wps.Count - 1][1];
        for (int i = wpBase; i < wps.Count; i++)
        {
            if (Dist2D(posY, posX, wps[i][0], wps[i][1]) >= LookaheadM)
            { laY = wps[i][0]; laX = wps[i][1]; break; }
        }

        double deltaY      = laY - posY;
        double deltaX      = laX - posX;
        double desiredAngle = Math.Atan2(deltaY, deltaX);
        double err         = AngleDiff(desiredAngle, state.Theta);

        vCmd = VMax * Math.Max(0.1, 1.0 - Math.Abs(err) / (Math.PI * 0.5));
        wCmd = Clamp(2.0 * err, -OmegaMax, OmegaMax);
    }

    private static void StepState(
        CartPose s, double vCmd, double wCmd, Random rng, double noise, double dt)
    {
        double v = Clamp(vCmd, 0.0, VMax);
        double w = Clamp(wCmd, -OmegaMax, OmegaMax);
        s.X     += (v + Gauss(rng, noise)) * Math.Cos(s.Theta) * dt;
        s.Y     += (v + Gauss(rng, noise)) * Math.Sin(s.Theta) * dt;
        s.Theta += w * dt + Gauss(rng, noise * 0.5);
        s.V      = v;
        s.Omega  = w;
    }

    private static List<HumanWalker> InitHumans(List<Cell> free, Random rng)
    {
        var humans = new List<HumanWalker>(NHumans);
        var used   = new HashSet<int>();
        int cap    = Math.Min(NHumans * 10, free.Count);
        while (humans.Count < NHumans && used.Count < cap)
        {
            int i = rng.Next(free.Count);
            if (!used.Add(i)) continue;
            humans.Add(new HumanWalker(
                free[i].Row * WorldBuilder.Res,
                free[i].Col * WorldBuilder.Res,
                rng.NextDouble() * 2.0 * Math.PI));
        }
        return humans;
    }

    private static void StepHumans(List<HumanWalker> humans, OccupancyGrid occ, Random rng)
    {
        foreach (var h in humans)
        {
            double ny = h.Y + HumanV * Math.Sin(h.Theta) * Dt;
            double nx = h.X + HumanV * Math.Cos(h.Theta) * Dt;
            int r = (int)(ny / WorldBuilder.Res);
            int c = (int)(nx / WorldBuilder.Res);
            if (occ.InBounds(r, c) && !occ.IsBlocked(r, c)) { h.Y = ny; h.X = nx; }
            else h.Theta = rng.NextDouble() * 2.0 * Math.PI;
        }
    }

    // ── Math utilities ────────────────────────────────────────────────────────

    private static double Dist2D(double y1, double x1, double y2, double x2)
    {
        double dy = y1 - y2, dx = x1 - x2;
        return Math.Sqrt(dy * dy + dx * dx);
    }

    private static double AngleDiff(double a, double b)
    {
        double d = (a - b + Math.PI) % (2.0 * Math.PI) - Math.PI;
        return d < -Math.PI ? d + 2.0 * Math.PI : d;
    }

    /// <summary>Box-Muller Gaussian sample.</summary>
    private static double Gauss(Random rng, double sigma)
    {
        double u1 = 1.0 - rng.NextDouble();
        double u2 = 1.0 - rng.NextDouble();
        return sigma * Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
    }

    private static double Clamp(double v, double lo, double hi)
        => v < lo ? lo : v > hi ? hi : v;

    private static int Clamp(int v, int lo, int hi)
        => v < lo ? lo : v > hi ? hi : v;

    private static double Round2(double v) => Math.Round(v, 2);
    private static double Round3(double v) => Math.Round(v, 3);
    private static double Round4(double v) => Math.Round(v, 4);
}
