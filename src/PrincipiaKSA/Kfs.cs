// Off until KSA releases kFS: it reads the n-body state, and Ap and Pe from KSA's Kepler orbit of it.

// using System.Runtime.CompilerServices;
// using HarmonyLib;
// using KSA;
// using KSA.Kfs;
// using KSA.Kfs.Host;
//
// namespace PrincipiaKSA;
//
// // kFS, KSA's scripting (in development: off unless KFS_PROTOTYPE=1 or `kfs on`), takes Ap and Pe from a Kepler orbit of
// // the current state. For the controlled vessel they come from the n-body prediction instead, and only from it: an apsis
// // the prediction hasn't found reads as NaN, and the vessel's kFS console says why. Other vessels keep kFS's own values.
// internal static class KfsApsides
// {
//     // The host sampling on this thread, as FlightData isn't told.
//     [ThreadStatic] internal static KfsVehicleHost? Sampling;
//
//     // Each computer's last report per apsis (periapsis, apoapsis), so a missing apsis is reported once, not every tick.
//     private static readonly ConditionalWeakTable<VehicleComputer, string?[]> Reported = new();
//
//     public static (double Altitude, double TimeTo) Read(VehicleComputer computer, Vehicle vehicle, bool apoapsis, double now)
//     {
//         string?[] reported = Reported.GetValue(computer, _ => new string?[2]);
//         int slot = apoapsis ? 1 : 0;
//         if (NBodyApsides.Next(vehicle, apoapsis, now) is { } a)
//         {
//             reported[slot] = null;
//             return (a.Altitude, a.Time - now);
//         }
//         string why = NBodyApsides.Missing(vehicle, apoapsis);
//         if (reported[slot] != why)
//         {
//             reported[slot] = why;
//             Report(computer, $"PrincipiaKSA: no {(apoapsis ? "apoapsis" : "periapsis")} on the n-body path, so it reads " +
//                              $"as NaN: {why}");
//         }
//         return (double.NaN, double.NaN);
//     }
//
//     public static void Report(VehicleComputer computer, string text)
//     {
//         computer.Enqueue(c => (c as VehicleComputer)?.Event(text));
//         Log.Info("[kfs] " + text);
//     }
// }
//
// [HarmonyPatch(typeof(KfsVehicleHost), nameof(KfsVehicleHost.Sample))]
// internal static class KfsSamplePatch
// {
//     [HarmonyPrefix]
//     private static void Prefix(KfsVehicleHost __instance) => KfsApsides.Sampling = __instance;
//
//     [HarmonyFinalizer]
//     private static Exception? Finalizer(Exception? __exception)
//     {
//         KfsApsides.Sampling = null;
//         return __exception;
//     }
// }
//
// // MSG_FLIGHT_DATA's apoapsis_m, periapsis_m and the times to them.
// [HarmonyPatch(typeof(KfsVehicleHost), "FlightData")]
// internal static class KfsFlightDataPatch
// {
//     [HarmonyPostfix]
//     private static void Postfix(ref FlightDataValues __result, ref FlightComputerNavigation nav)
//     {
//         try
//         {
//             if (KfsApsides.Sampling is not { } host || !NBodyApsides.Applies(host.Vehicle))
//             {
//                 return;
//             }
//             double now = GameTime.ToSecondsSinceJ2000(nav.Time);
//             var (apoapsis, toApoapsis) = KfsApsides.Read(host.Computer, host.Vehicle, apoapsis: true, now);
//             var (periapsis, toPeriapsis) = KfsApsides.Read(host.Computer, host.Vehicle, apoapsis: false, now);
//             __result = __result with
//             {
//                 ApoapsisM = apoapsis, TimeToApoapsisS = toApoapsis,
//                 PeriapsisM = periapsis, TimeToPeriapsisS = toPeriapsis,
//             };
//         }
//         catch (Exception e)
//         {
//             Log.WarnOnce("[kfs] n-body Ap/Pe for kFS", e);
//         }
//     }
// }
//
// // plan_circularize burns at the prediction's next apsis; without one the plan fails, with the reason in kFS's console.
// [HarmonyPatch(typeof(KfsServices), "Plan")]
// internal static class KfsPlanPatch
// {
//     [ThreadStatic] private static string? _missing;
//
//     [HarmonyPrefix]
//     private static void Prefix() => _missing = null;
//
//     [HarmonyTranspiler]
//     private static IEnumerable<CodeInstruction> Transpiler(IEnumerable<CodeInstruction> instructions) =>
//         Patching.ReplaceCalls(instructions, "[kfs] KfsServices.Plan doesn't read the next apsides; plan_circularize " +
//                               "keeps KSA's conic", expected: 2,
//             (AccessTools.Method(typeof(Orbit), nameof(Orbit.GetNextPeriapsisTime)),
//              AccessTools.Method(typeof(KfsPlanPatch), nameof(NextPeriapsisTime))),
//             (AccessTools.Method(typeof(Orbit), nameof(Orbit.GetNextApoapsisTime)),
//              AccessTools.Method(typeof(KfsPlanPatch), nameof(NextApoapsisTime))));
//
//     private static UniverseTime? NextPeriapsisTime(Orbit orbit, UniverseTime now) => Next(orbit, now, apoapsis: false);
//
//     private static UniverseTime? NextApoapsisTime(Orbit orbit, UniverseTime now) => Next(orbit, now, apoapsis: true);
//
//     private static UniverseTime? Next(Orbit orbit, UniverseTime now, bool apoapsis)
//     {
//         if (Program.ControlledVehicle is not { } vehicle || !ReferenceEquals(vehicle.Orbit, orbit) ||
//             !NBodyApsides.Applies(vehicle))
//         {
//             return apoapsis ? orbit.GetNextApoapsisTime(now) : orbit.GetNextPeriapsisTime(now);
//         }
//         if (NBodyApsides.Next(vehicle, apoapsis, GameTime.ToSecondsSinceJ2000(now)) is { } a)
//         {
//             return GameTime.FromSecondsSinceJ2000(a.Time);
//         }
//         _missing = $"no {(apoapsis ? "apoapsis" : "periapsis")} on the n-body path: " +
//                    NBodyApsides.Missing(vehicle, apoapsis);
//         return null;
//     }
//
//     [HarmonyPostfix]
//     private static void Postfix(ref (Burn? Burn, string? Reason) __result)
//     {
//         if (_missing is { } why && __result.Burn is null)
//         {
//             __result = (null, "PrincipiaKSA: " + why);
//             Log.Info("[kfs] plan_circularize failed: " + why);
//         }
//         _missing = null;
//     }
// }
