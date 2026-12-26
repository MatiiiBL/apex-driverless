#pragma once

// Formula Student scoring (Formula Student Rules 2026, v1.0; docs/strategy.md, section 1).
// In the Driverless Cup only the trackdrive formula applies; the efficiency formula belongs to
// the EV/CV classes' endurance and is used here only for the assumed energy-limited scenario
// (S2), where its points are labelled hypothetical.
namespace apex::strategy {

// D 9.3.3 and D 9.3.4: 0.75 Pmax (Tmax / Tteam - 1) + 0.025 Pmax per completed lap, with
// Tmax = 2 Tmin, Tteam capped at Tmax. Tmin is the fastest corrected time of the field (an
// assumption in simulation), so a team faster than it is itself the fastest and scores as at
// Tmin. Non-positive times score the completed laps alone.
[[nodiscard]] double trackdrive_points(double t_team, double t_min, int laps_completed,
                                       double p_max = 200.0);
// d(points)/d(Tteam) = -0.75 Pmax Tmax / Tteam^2 for Tmin <= Tteam < Tmax (points per second,
// < 0), else 0.
[[nodiscard]] double trackdrive_points_slope(double t_team, double t_min, double p_max = 200.0);

// D 9.4.2: efficiency factor EF = T^2 E (T uncorrected driving time in s, E used energy in kWh).
[[nodiscard]] double efficiency_factor(double time, double energy_kwh);
// D 9.4.1: Pmax ((EFmax - EFteam) / (EFmax - EFmin))^2 with EFmax = 2 EFmin; 0 above EFmax.
[[nodiscard]] double efficiency_points(double ef_team, double ef_min, double p_max = 75.0);

}  // namespace apex::strategy
