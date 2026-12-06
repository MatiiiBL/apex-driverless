#include "apex/strategy/lap_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "apex/core/angles.hpp"
#include "apex/planning/planning.hpp"

namespace apex::strategy {

namespace {
constexpr double kSecondsPerHour = 3600.0;
}  // namespace

namespace detail {

// The magic formula's normalized lateral force sin(C atan(B a - E (B a - atan(B a)))) at slip a.
double magic_shape(const TireParams& tire, double alpha) {
    const double b_alpha = tire.B * alpha;
    return std::sin(tire.C * std::atan(b_alpha - tire.E * (b_alpha - std::atan(b_alpha))));
}

// The slip angle (rad, >= 0) at which an axle carries lateral force |fy| next to longitudinal
// force fx: the inverse of the simulator's tyre model, the magic formula scaled by the friction
// ellipse sqrt(1 - (fx / (mu fz))^2) (sim::VehicleModel). Past the peak, the peak's slip angle.
double slip_angle(const TireParams& tire, double mu, double fz, double fx, double fy) {
    const double capacity = mu * fz;
    if (!(capacity > 0.0)) return 0.0;
    const double used = std::min(1.0, std::abs(fx) / capacity);
    const double available = capacity * std::sqrt(1.0 - used * used);
    // The peak of the shape, where C atan(.) = pi / 2 (for C <= 1 the force only saturates).
    const double peak_x = tire.C > 1.0 ? std::tan(0.5 * kPi / tire.C) : 1e3;
    const double u = available > 0.0 ? std::min(1.0, std::abs(fy) / available) : 1.0;
    if (tire.E == 0.0) {
        // x = B alpha: sin(C atan(x)) = u, on the rising branch.
        const double x = u >= 1.0 ? peak_x : std::tan(std::asin(u) / tire.C);
        return std::min(x, peak_x) / tire.B;
    }
    // General E: the shape's argument phi(x) = x - E (x - atan x) is increasing in x = B alpha
    // for E < 1 (phi' = 1 - E x^2 / (1 + x^2) > 0), so the peak is where phi(x) = peak_x; with
    // E = 1 phi saturates below pi / 2 and the peak is taken at the search bound. Below the peak
    // the shape is increasing, so bisection on [0, peak] inverts it.
    const auto phi = [&](double x) { return x - tire.E * (x - std::atan(x)); };
    double x_hi = 1.0;
    for (int i = 0; i < 200 && phi(x_hi) < peak_x && x_hi < 1e12; ++i) x_hi *= 2.0;
    double x_lo = 0.0;
    for (int i = 0; i < 200; ++i) {
        const double mid = 0.5 * (x_lo + x_hi);
        (phi(mid) < peak_x ? x_lo : x_hi) = mid;
    }
    const double alpha_peak = x_hi / tire.B;
    if (u >= 1.0) return alpha_peak;
    double lo = 0.0;
    double hi = alpha_peak;
    for (int i = 0; i < 100; ++i) {
        const double mid = 0.5 * (lo + hi);
        (magic_shape(tire, mid) < u ? lo : hi) = mid;
    }
    return hi;
}

}  // namespace detail

using detail::slip_angle;

VehicleParams lap_vehicle(const VehicleParams& nominal, const PowertrainModels& models,
                          const PowertrainState& start, const LapAction& action) {
    VehicleParams car = nominal;
    if (models.battery.enabled) {
        car.max_power = models.battery.eta_drive *
                        max_outlet_power(models.battery, start.soc, action.power_cap);
        const double rho = std::clamp(action.regen, 0.0, 1.0);
        car.brake_split_front =
            rho * nominal.drive_split_front + (1.0 - rho) * nominal.brake_split_front;
    } else {
        car.max_power = std::min(nominal.max_power, action.power_cap);
    }
    return car;
}

LapOutcome simulate_lap(const Trajectory& path, const VehicleParams& nominal,
                        const PowertrainModels& models, const PowertrainState& start,
                        const LapAction& action, double max_speed) {
    if (!path.closed()) throw std::invalid_argument("simulate_lap: the path must be closed");
    const VehicleParams car = lap_vehicle(nominal, models, start, action);
    Trajectory lap = path;
    planning::apply_speed_profile(lap, car,
                                  {.grip_factor = action.grip_factor, .max_speed = max_speed});

    const auto& points = lap.points();
    const std::size_t n = points.size();
    const double length = car.wheelbase();
    const double yaw_share[2] = {car.lr / length, car.lf / length};
    const double static_load[2] = {car.mass * kGravity * car.lr / length,
                                   car.mass * kGravity * car.lf / length};
    const double aero_share[2] = {car.aero_balance_front, 1.0 - car.aero_balance_front};
    const TireParams* tires[2] = {&car.front_tire, &car.rear_tire};
    const double rho = std::clamp(action.regen, 0.0, 1.0);

    LapOutcome out;
    PowertrainState state = start;
    for (std::size_t a = 0; a < 2; ++a) {
        state.grip[a] = grip_scale(models.tyre, state.t_tyre[a], state.wear[a]);
    }
    out.max_t_tyre = std::max(state.t_tyre[0], state.t_tyre[1]);
    out.min_grip = std::min(state.grip[0], state.grip[1]);
    for (std::size_t i = 0; i < n; ++i) {
        const TrajectoryPoint& p0 = points[i];
        const TrajectoryPoint& p1 = points[(i + 1) % n];
        const double ds = (i + 1 < n ? p1.s : lap.length()) - p0.s;
        const double v = 0.5 * (p0.speed + p1.speed);
        const double dt = ds / v;  // exact for constant acceleration, as profile_time
        const double accel = p0.accel;
        const double kappa = 0.5 * (p0.curvature + p1.curvature);

        const double downforce = car.downforce(v);
        const double resistance =
            car.drag(v) + car.rolling_resistance * (car.mass * kGravity + downforce);
        const double force = car.mass * accel + resistance;  // total longitudinal tyre force

        // Longitudinal force per axle: drive through the drive split, braking partly through
        // the motors (drive split) and the rest through the hydraulics (brake split).
        double regen = 0.0;
        double fx[2];
        if (force >= 0.0) {
            fx[0] = nominal.drive_split_front * force;
        } else {
            const double brake = -force;
            regen = regen_force(models.battery, rho, brake, v);
            fx[0] =
                -(nominal.drive_split_front * regen + nominal.brake_split_front * (brake - regen));
        }
        fx[1] = force - fx[0];

        const double lateral = car.mass * v * v * kappa;
        const double transfer = car.cg_height * force / length;
        PowertrainInputs in{.speed = v, .p_out = outlet_power(models.battery, force, regen, v)};
        for (std::size_t a = 0; a < 2; ++a) {
            const double fz =
                static_load[a] + aero_share[a] * downforce + (a == 0 ? -transfer : transfer);
            const double fy = yaw_share[a] * lateral;
            const TireParams& tire = *tires[a];
            const double mu = tire.mu * state.grip[a];  // the tyre's true friction now
            const AxleLoad load{.fx = fx[a],
                                .fy = fy,
                                .fz = fz,
                                .alpha = slip_angle(tire, mu, fz, fx[a], fy),
                                .mu = mu};
            in.p_slip[a] = sliding_power(load, v, models.tyre.slip_peak);
            out.slip_energy[a] += in.p_slip[a] * dt;
        }

        step_powertrain(models.tyre, models.battery, state, in, dt);
        out.time += dt;
        if (in.p_out < 0.0) out.regen_wh -= in.p_out * dt / kSecondsPerHour;
        out.max_p_out = std::max(out.max_p_out, in.p_out);
        out.max_t_tyre = std::max({out.max_t_tyre, state.t_tyre[0], state.t_tyre[1]});
        out.min_grip = std::min({out.min_grip, state.grip[0], state.grip[1]});
    }
    out.utilisation = action.grip_factor / out.min_grip;
    out.energy_wh = state.e_meter_wh - start.e_meter_wh;
    out.end = state;
    return out;
}

PowertrainInputs estimate_inputs(const VehicleParams& nominal, const PowertrainModels& models,
                                 const PowertrainState& state, double speed, double force,
                                 double lateral_accel, double regen) {
    const VehicleParams& car = nominal;
    const double v = std::abs(speed);
    const double length = car.wheelbase();
    const double yaw_share[2] = {car.lr / length, car.lf / length};
    const double static_load[2] = {car.mass * kGravity * car.lr / length,
                                   car.mass * kGravity * car.lf / length};
    const double aero_share[2] = {car.aero_balance_front, 1.0 - car.aero_balance_front};
    const TireParams* tires[2] = {&car.front_tire, &car.rear_tire};
    const double downforce = car.downforce(v);

    double regen_n = 0.0;
    double fx[2];
    if (force >= 0.0) {
        fx[0] = car.drive_split_front * force;
    } else {
        const double brake = -force;
        regen_n = regen_force(models.battery, std::clamp(regen, 0.0, 1.0), brake, v);
        fx[0] = -(car.drive_split_front * regen_n + car.brake_split_front * (brake - regen_n));
    }
    fx[1] = force - fx[0];

    const double lateral = car.mass * lateral_accel;
    const double transfer = car.cg_height * force / length;
    PowertrainInputs in{.speed = v, .p_out = outlet_power(models.battery, force, regen_n, v)};
    if (!models.tyre.enabled) return in;
    for (std::size_t a = 0; a < 2; ++a) {
        const double fz =
            static_load[a] + aero_share[a] * downforce + (a == 0 ? -transfer : transfer);
        const double fy = yaw_share[a] * lateral;
        const double mu = tires[a]->mu * state.grip[a];
        const AxleLoad load{.fx = fx[a],
                            .fy = fy,
                            .fz = fz,
                            .alpha = slip_angle(*tires[a], mu, fz, fx[a], fy),
                            .mu = mu};
        in.p_slip[a] = sliding_power(load, v, models.tyre.slip_peak);
    }
    return in;
}

}  // namespace apex::strategy
