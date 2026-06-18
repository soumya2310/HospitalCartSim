// HospitalCart.Core/Models.cs
// Domain models for the hospital supply cart IoT fleet management system.
// Reference: Chattopadhyay, S. Future Internet (2026).

using System.Text.Json.Serialization;

namespace HospitalCart.Core;

// ── Physical pose ─────────────────────────────────────────────────────────────

/// <summary>Differential-drive cart pose in 2-D hospital floor map.</summary>
public sealed class CartPose
{
    public double X     { get; set; }   // metres, east
    public double Y     { get; set; }   // metres, north
    public double Theta { get; set; }   // radians, 0 = east
    public double V     { get; set; }   // linear velocity m/s
    public double Omega { get; set; }   // angular velocity rad/s

    public CartPose() { }

    public CartPose(double x, double y, double theta, double v = 0.0, double omega = 0.0)
    {
        X = x; Y = y; Theta = theta; V = v; Omega = omega;
    }

    public CartPose Clone() => new CartPose(X, Y, Theta, V, Omega);
}

// ── IoT telemetry ─────────────────────────────────────────────────────────────

/// <summary>Payload sent to Azure IoT Hub every 5 s from each edge cart.</summary>
public sealed class CartTelemetry
{
    [JsonPropertyName("cartId")]           public string CartId          { get; set; } = string.Empty;
    [JsonPropertyName("facilityId")]       public string FacilityId      { get; set; } = string.Empty;
    [JsonPropertyName("timestampUtcMs")]   public long   TimestampUtcMs  { get; set; }
    [JsonPropertyName("posX")]             public double PosX            { get; set; }
    [JsonPropertyName("posY")]             public double PosY            { get; set; }
    [JsonPropertyName("headingDeg")]       public double HeadingDeg      { get; set; }
    [JsonPropertyName("speedMs")]          public double SpeedMs         { get; set; }
    [JsonPropertyName("navStatus")]        public string NavStatus       { get; set; } = "IDLE";
    [JsonPropertyName("batteryPct")]       public int    BatteryPct      { get; set; }
    [JsonPropertyName("payloadKg")]        public double PayloadKg       { get; set; }
    [JsonPropertyName("obstacleDistM")]    public double ObstacleDistM   { get; set; }
    [JsonPropertyName("recoveryCount")]    public int    RecoveryCount   { get; set; }
    [JsonPropertyName("locErrorM")]        public double LocErrorM       { get; set; }
    [JsonPropertyName("inferenceMs")]      public double InferenceMs     { get; set; }
}

/// <summary>Cloud-to-device navigation command.</summary>
public sealed class NavCommand
{
    [JsonPropertyName("commandType")]  public string CommandType { get; set; } = "NAVIGATE";
    [JsonPropertyName("goalX")]        public double GoalX       { get; set; }
    [JsonPropertyName("goalY")]        public double GoalY       { get; set; }
    [JsonPropertyName("priority")]     public int    Priority    { get; set; } = 1;
    [JsonPropertyName("supplyId")]     public string SupplyId    { get; set; } = string.Empty;
    [JsonPropertyName("requestedBy")]  public string RequestedBy { get; set; } = string.Empty;
}

// ── Navigation results ────────────────────────────────────────────────────────

/// <summary>Per-trial navigation result — matches Python simulation CSV schema.</summary>
public sealed class TrialResult
{
    public int    Trial              { get; set; }
    public string Layout             { get; set; } = string.Empty;
    public bool   Success            { get; set; }
    public double TimeS              { get; set; }
    public double PathLenM           { get; set; }
    public double StraightM          { get; set; }
    public int    RecoveryCount      { get; set; }
    public int    CollisionCount     { get; set; }
    public double LocalizationErrorM { get; set; }
    public string ResultCode         { get; set; } = string.Empty;
    public double PlanningMs         { get; set; }

    public double Efficiency => PathLenM > 0 ? StraightM / PathLenM : 0.0;
}

// ── Layout configuration ──────────────────────────────────────────────────────

/// <summary>Hospital floor layout dimensions.</summary>
public sealed class LayoutConfig
{
    public string Key     { get; }
    public string Name    { get; }
    public double WidthM  { get; }
    public double HeightM { get; }

    public LayoutConfig(string key, string name, double widthM, double heightM)
    {
        Key = key; Name = name; WidthM = widthM; HeightM = heightM;
    }

    public static readonly LayoutConfig[] All =
    {
        new LayoutConfig("A", "Small acute ward",   30.0, 20.0),
        new LayoutConfig("B", "Medium ward block",  50.0, 30.0),
        new LayoutConfig("C", "Large corridor hub", 70.0, 40.0),
    };
}

// ── Fleet state ───────────────────────────────────────────────────────────────

public enum CartStatus { Idle, Navigating, Recovery, Charging, Error }

/// <summary>Fleet-level cart state maintained by the cloud service.</summary>
public sealed class CartFleetEntry
{
    public string     CartId         { get; set; } = string.Empty;
    public string     FacilityId     { get; set; } = string.Empty;
    public CartStatus Status         { get; set; } = CartStatus.Idle;
    public double     LastX          { get; set; }
    public double     LastY          { get; set; }
    public int        BatteryPct     { get; set; } = 100;
    public long       LastSeenUtcMs  { get; set; }
    public int        TotalTrials    { get; set; }
    public int        SuccessTrials  { get; set; }
    public double     TotalDistanceM { get; set; }
}

// ── Monte Carlo parameter and result types ────────────────────────────────────

/// <summary>Sampled parameters for one Monte Carlo draw.</summary>
public sealed class McParams
{
    public double BomPerCart    { get; set; }
    public double TradCostMo    { get; set; }
    public double LabourFrac    { get; set; }
    public double FleetOpexMo   { get; set; }
    public double AiCarbonTYr   { get; set; }
    public double TradCarbonTYr { get; set; }
}

/// <summary>Economic and carbon outputs for one Monte Carlo draw.</summary>
public sealed class McOutputs
{
    public double NetSaveMo   { get; set; }
    public double PaybackMo   { get; set; }
    public double CarbonDelta { get; set; }
    public double RenewableYr { get; set; }
}

/// <summary>Aggregated Monte Carlo summary statistics.</summary>
public sealed class McSummary
{
    public int    NDraws            { get; set; }
    public int    Seed              { get; set; }
    public double MeanNetSaveUsd    { get; set; }
    public double MedianNetSaveUsd  { get; set; }
    public double P10NetSave        { get; set; }
    public double P90NetSave        { get; set; }
    public double PctSavePositive   { get; set; }
    public double MedianPaybackMo   { get; set; }
    public double PctPaybackLt6Yr   { get; set; }
    public double MeanCarbonDelta   { get; set; }
    public double MedianCarbonDelta { get; set; }
    public double MedianRenewableYr { get; set; }
}
