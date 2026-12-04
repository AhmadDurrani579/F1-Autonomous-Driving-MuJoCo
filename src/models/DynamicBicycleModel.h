#pragma once

struct DynamicBicycleState {
    double x = 0.0;
    double y = 0.0;
    double heading = 0.0;

    double vx = 0.0;
    double vy = 0.0;
    double yawRate = 0.0;
};

struct DynamicBicycleControl {
    double steering = 0.0;
    double acceleration = 0.0;
};

struct DynamicBicycleParameters {
    double mass = 0.0;
    double yawInertia = 0.0;

    double frontAxleDistance = 0.0;
    double rearAxleDistance = 0.0;

    double frontCorneringStiffness = 0.0;
    double rearCorneringStiffness = 0.0;
};

class DynamicBicycleModel {
public:
    explicit DynamicBicycleModel(
        const DynamicBicycleParameters& parameters
    );

    DynamicBicycleState predict(
        const DynamicBicycleState& state,
        const DynamicBicycleControl& control,
        double dt
    ) const;

private:
    DynamicBicycleParameters parameters_;
};
