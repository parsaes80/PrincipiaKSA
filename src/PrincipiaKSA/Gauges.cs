using HarmonyLib;
using KSA;

namespace PrincipiaKSA;

// KSA's Ap/Pe gauges and warp-to buttons read the osculating conic, whose apsides n-body gravity keeps moving; they
// show the prediction's next apsides about the parent instead (none: 0, which KSA shows blank).
internal static class NBodyApsides
{
    public static bool Applies(Vehicle vehicle) =>
        PrincipiaSystem.Current is { Driving: true } && vehicle == Program.ControlledVehicle;

    public static (double Time, double Altitude)? Next(Vehicle vehicle, bool apoapsis) =>
        Next(vehicle, apoapsis, GameTime.Now);

    public static (double Time, double Altitude)? Next(Vehicle vehicle, bool apoapsis, double now)
    {
        if (Predictor.PredictionFor(vehicle) is not { } prediction ||
            !ReferenceEquals(prediction.ParentApsides.Parent, vehicle.Orbit.Parent))
        {
            return null;
        }
        return prediction.ParentApsides.Next(apoapsis, now);
    }

    // Off with Kfs.cs, its only user.
    // // Why Next has no apsis: the same text while the reason stands, for kFS's console.
    // public static string Missing(Vehicle vehicle, bool apoapsis)
    // {
    //     string apsis = apoapsis ? "apoapsis" : "periapsis";
    //     string parent = (vehicle.Orbit.Parent as IObjectId)?.Id ?? "the parent body";
    //     if (Predictor.PredictionFor(vehicle) is not { } prediction)
    //     {
    //         return $"there is no n-body prediction to read it from: turn on Prediction in the PrincipiaKSA window, or wait " +
    //                "for it to be computed";
    //     }
    //     if (!ReferenceEquals(prediction.ParentApsides.Parent, vehicle.Orbit.Parent))
    //     {
    //         return $"the n-body prediction is being recomputed about {parent}";
    //     }
    //     if (double.IsFinite(prediction.ParentApsides.FinalExit))
    //     {
    //         return $"the n-body path leaves {parent}'s sphere of influence before another {apsis}";
    //     }
    //     if (prediction.Impact)
    //     {
    //         return $"the n-body path hits the surface before the next {apsis}";
    //     }
    //     if (prediction.AwaitingPlanets)
    //     {
    //         return $"the n-body prediction is still being extended and doesn't reach the next {apsis} yet";
    //     }
    //     return $"the n-body prediction ends before the next {apsis}: raise its Steps in the PrincipiaKSA window";
    // }

    // Replace Orbit.PeriapsisAltitude and ApoapsisAltitude in Program.UpdateGauges.
    public static double PeriapsisAltitude(Orbit orbit) => Altitude(orbit, apoapsis: false);

    public static double ApoapsisAltitude(Orbit orbit) => Altitude(orbit, apoapsis: true);

    private static double Altitude(Orbit orbit, bool apoapsis)
    {
        try
        {
            if (Program.ControlledVehicle is { } vehicle && ReferenceEquals(vehicle.Orbit, orbit) &&
                Applies(vehicle))
            {
                return Next(vehicle, apoapsis)?.Altitude ?? 0;
            }
        }
        catch (Exception e)
        {
            Log.WarnOnce("[gauges] n-body Ap/Pe", e);
        }
        return apoapsis ? orbit.ApoapsisAltitude : orbit.PeriapsisAltitude;
    }
}

[HarmonyPatch(typeof(Program), "UpdateGauges")]
internal static class GaugeApsidesPatch
{
    [HarmonyTranspiler]
    private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions)
    {
        return Patching.ReplaceCalls(instructions, "[gauges] Program.UpdateGauges doesn't read Ap and Pe once each; " +
                                     "the gauges may show KSA's conic", expected: 2,
            (AccessTools.PropertyGetter(typeof(Orbit), nameof(Orbit.PeriapsisAltitude)),
             AccessTools.Method(typeof(NBodyApsides), nameof(NBodyApsides.PeriapsisAltitude))),
            (AccessTools.PropertyGetter(typeof(Orbit), nameof(Orbit.ApoapsisAltitude)),
             AccessTools.Method(typeof(NBodyApsides), nameof(NBodyApsides.ApoapsisAltitude))));
    }
}

[HarmonyPatch(typeof(Vehicle), nameof(Vehicle.UpdatePerFrameData))]
internal static class WarpToApsisPatch
{
    private static readonly AccessTools.FieldRef<Vehicle, UniverseTime> NextPeriapsisTime =
        AccessTools.FieldRefAccess<Vehicle, UniverseTime>("_nextPeriapsisTime");
    private static readonly AccessTools.FieldRef<Vehicle, UniverseTime> NextApoapsisTime =
        AccessTools.FieldRefAccess<Vehicle, UniverseTime>("_nextApoapsisTime");
    private static readonly AccessTools.FieldRef<Vehicle, UniverseTime> NextPatchEventTime =
        AccessTools.FieldRefAccess<Vehicle, UniverseTime>("_nextPatchEventTime");

    [HarmonyPostfix]
    private static void Postfix(Vehicle __instance)
    {
        using var profiled = FrameProfiler.WarpApsides.Measure();
        try
        {
            if (!NBodyApsides.Applies(__instance))
            {
                return;
            }
            UniverseTime Time((double Time, double Altitude)? apsis) =>
                apsis is { } a ? GameTime.FromSecondsSinceJ2000(a.Time) : UniverseTime.EndOfTime;
            NextPeriapsisTime(__instance) = Time(NBodyApsides.Next(__instance, apoapsis: false));
            NextApoapsisTime(__instance) = Time(NBodyApsides.Next(__instance, apoapsis: true));
            // As KSA's: the next encounter or escape (not an impact), here where the prediction crosses a sphere.
            double now = GameTime.Now;
            NextPatchEventTime(__instance) =
                Predictor.PredictionFor(__instance)?.Markers.FirstOrDefault(m =>
                    m.Kind == Prediction.MarkerKind.Sphere && m.Listed && m.Time > now) is { } crossing
                    ? GameTime.FromSecondsSinceJ2000(crossing.Time)
                    : UniverseTime.EndOfTime;
        }
        catch (Exception e)
        {
            Log.WarnOnce("[gauges] n-body warp-to times", e);
        }
    }
}
