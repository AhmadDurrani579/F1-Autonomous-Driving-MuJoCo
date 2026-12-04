#pragma once

#include <cmath>
#include <stdexcept>

// Exact-discrete second-order actuator under constant command over dt.
// Template supports both CasADi MX and scalar double without divergent models.
class SteeringSecondOrder {
public:
    SteeringSecondOrder(double wn, double zeta, double dt)
        : wn2_(wn * wn), damping_(2.0 * zeta * wn), dt_(dt) {
        if (!(wn > 0.0) || !(zeta > 0.0 && zeta < 1.0) ||
            !(dt > 0.0)) {
            throw std::invalid_argument("Invalid second-order steering parameters");
        }
        const double wd = wn * std::sqrt(1.0 - zeta * zeta);
        const double expPart = std::exp(-zeta * wn * dt);
        const double c = std::cos(wd * dt);
        const double s = std::sin(wd * dt) / wd;
        a00_ = expPart * (c + zeta * wn * s);
        a01_ = expPart * s;
        a10_ = -wn2_ * a01_;
        a11_ = expPart * (c - zeta * wn * s);
    }

    template <typename T>
    void step(const T& angle, const T& rate, const T& command,
              T& nextAngle, T& nextRate) const {
        nextAngle = a00_ * angle + a01_ * rate + (1.0 - a00_) * command;
        nextRate = a10_ * angle + a11_ * rate - a10_ * command;
    }

    template <typename T>
    T meanAngle(const T& angle, const T& rate,
                const T& nextAngle, const T& nextRate,
                const T& command) const {
        // Integrating rate' = -wn^2(angle-command) - damping*rate
        // gives the exact mean angle over the step.
        return command - ((nextRate - rate) + damping_ *
                          (nextAngle - angle)) / (wn2_ * dt_);
    }

private:
    double wn2_, damping_, dt_;
    double a00_, a01_, a10_, a11_;
};
