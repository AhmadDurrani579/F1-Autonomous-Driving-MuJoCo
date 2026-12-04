#pragma once

struct MPCConfig {
    // Prediction settings
    int horizon = 20;
    double dt = 0.1;

    // Experimental actuator-aware MPC.
    // Disabled by default.
    bool enableSteeringDynamics = true;
    // Retained for baseline compatibility; not used by second-order prediction.
    double steeringResponseTime = 1.2;
    // Stationary steering-step fit; validate again under driving loads.
    double steeringNaturalFrequency = 52.41;  // radians/second
    double steeringDampingRatio = 0.988;


    // Vehicle geometry
    double wheelbase = 3.6;

    // Control constraints
    double maxSteering = 0.4;
    double maxSteeringRate = 0.5; // radians per second
    double minAcceleration = -2.0;
    double maxAcceleration = 2.0;

    // Initial speed limit (m/s)
    double maxSpeed = 30.0;

    // Curvature-aware racing speed planner
    bool enableCurvatureSpeedPlanner = true;

    // Initial conservative test value, not a measured tyre-grip limit
    double maxLateralAcceleration = 6.0;  // m/s²

    // Planner acceleration and braking limits
    double maxPlannedAcceleration = 2.0;   // m/s²
    double maxPlannedDeceleration = 2.0;   // m/s²

    // Avoid division by zero on straight sections
    double curvatureEpsilon = 1e-5;

    // Cost-function weights (initial values)
    double positionWeight = 10.0;
    double headingWeight = 5.0;
    double speedWeight = 2.0;
    double steeringWeight = 0.1;
    double steeringSmoothnessWeight = 20.0;
    double steeringSecondDifferenceWeight = 0.0;
    double accelerationWeight = 0.1;
};
