# HospitalCartSim — C# / .NET 8 Reference Implementation

**A Cloud-Integrated Edge AI Architecture for IoT Fleet Management of Autonomous
Motorized Supply Carts in Smart Hospital Environments**

Chattopadhyay, S. *Future Internet*, MDPI (2026).
GitHub: <https://github.com/soumya2310/hospital-cart-iot>

---

## Solution Structure

```
HospitalCartSim.sln
src/
  Core/           HospitalCart.Core          — Domain models (CartPose, CartTelemetry, …)
  Navigation/     HospitalCart.Navigation    — OccupancyGrid, A* planner, KinematicSimulator
  Analysis/       HospitalCart.Analysis      — Monte Carlo techno-economic + carbon analysis
  IoT/            HospitalCart.IoT           — IIoTTransport abstraction + FleetManager
  Infrastructure/ HospitalCart.Infrastructure — CLI entry point (executable)
```

### No External NuGet Packages Required

The solution is fully self-contained using .NET 8 Base Class Library only.
The `HospitalCart.IoT` project defines an `IIoTTransport` interface; the
production Azure SDK implementation (`Microsoft.Azure.Devices.Client`) is
injected at deployment time — not required to build or run this repo.

---

## Prerequisites

- [.NET 8 SDK](https://dotnet.microsoft.com/download/dotnet/8.0) (8.0.100 or later)

Verify: `dotnet --version`

---

## Build

```bash
dotnet restore HospitalCartSim.sln
dotnet build   HospitalCartSim.sln -c Release
```

Expected output: **Build succeeded. 0 Warning(s). 0 Error(s).**

---

## Run

```bash
# All modes (sim + Monte Carlo + telemetry dataset)
dotnet run --project src/Infrastructure -c Release -- \
    --mode all --trials 200 --draws 100000 --seed 20260603

# Navigation simulation only (single layout)
dotnet run --project src/Infrastructure -c Release -- \
    --mode sim --layout A --trials 50

# Monte Carlo sensitivity analysis only
dotnet run --project src/Infrastructure -c Release -- \
    --mode mc --draws 50000

# Generate IoT telemetry CSV dataset only
dotnet run --project src/Infrastructure -c Release -- \
    --mode data --out results/

# Fleet manager + IoT client demo (console transport, 30 s)
dotnet run --project src/Infrastructure -c Release -- \
    --mode iot
```

### CLI Flags

| Flag        | Default      | Description                              |
|-------------|-------------|------------------------------------------|
| `--mode`    | `all`        | `all` / `sim` / `mc` / `data` / `iot`   |
| `--trials`  | `200`        | Navigation trials per layout             |
| `--draws`   | `100000`     | Monte Carlo draws                        |
| `--seed`    | `20260603`   | Random seed (matches Python scripts)     |
| `--layout`  | `all`        | `A` / `B` / `C` / `all`                 |
| `--out`     | `results_csharp` | Output directory                     |

---

## Output Files

| File                           | Description                                      |
|--------------------------------|--------------------------------------------------|
| `nav_results_csharp.csv`       | Per-trial navigation results (600 rows)          |
| `nav_results_csharp.json`      | Navigation summary with per-layout statistics    |
| `sensitivity_csharp.json`      | Monte Carlo summary (matches Python output)      |
| `telemetry_sample_csharp.csv`  | 125 carts × 24 h = 3,000 IoT telemetry rows     |

---

## Expected Results (seed 20260603, 200 trials/layout)

| Layout | Success% | CFree% | Time p50 (s) | Path p50 (m) |
|--------|----------|--------|-------------|-------------|
| A      | 100.0%   | ~85%   | ~48          | ~19         |
| B      | 100.0%   | ~85%   | ~75          | ~34         |
| C      | ~95.0%   | ~83%   | ~77          | ~48         |
| **Overall** | **~98.3%** | | | |

Monte Carlo (100,000 draws): **P(saving > 0) = 100%**, median payback ≈ 59 months,
carbon delta median ≈ 7.44 t CO₂e/yr, renewable breakeven ≈ 2.72 yr.

---

## Architecture Notes

### HospitalCart.Core
Pure domain types with no dependencies. `CartPose`, `CartTelemetry`,
`NavCommand`, `TrialResult`, `LayoutConfig`, `CartFleetEntry`, `McParams`,
`McOutputs`, `McSummary`.

### HospitalCart.Navigation
- **`WorldBuilder`** — Builds 2-D occupancy grids for three hospital floor layouts
  (30×20 m, 50×30 m, 70×40 m) at 0.10 m/cell with 0.30 m inflation radius.
- **`AStarPlanner`** — 8-connected A* with Euclidean heuristic and tie-breaking.
- **`KinematicSimulator`** — Differential-drive cart simulator with pure-pursuit
  control, Gaussian odometry noise, random-walk human obstacle agents, and
  stuck-detection + A* replanning recovery.

### HospitalCart.Analysis
`MonteCarloAnalysis.Run(nDraws, seed)` samples six triangular distributions
(BOM cost, traditional labour cost, labour fraction, fleet OPEX, AI carbon
intensity, traditional carbon intensity) and computes economic and sustainability
statistics matching Python `sensitivity_analysis.py`.

### HospitalCart.IoT
- **`IIoTTransport`** — Pluggable interface: implement against
  `Microsoft.Azure.Devices.Client.DeviceClient` for production.
- **`ConsoleIoTTransport`** — Zero-dependency stub for CI and simulation runs.
- **`CartIoTClient`** — Telemetry loop (5 s interval) + C2D command receiver.
- **`FleetManager`** — Thread-safe cloud-side state tracker with nearest-cart routing.

---

## Connecting to Azure IoT Hub (Production)

1. Add `Microsoft.Azure.Devices.Client` to `HospitalCart.IoT.csproj`.
2. Implement `IIoTTransport` using `DeviceClient.CreateFromConnectionString(…)`.
3. Inject your implementation into `CartIoTClient` constructor.

No other changes to the codebase are required.
