#pragma once

#include "SceneBuilder.h"

class vtkTransform;

// Arcade kart: kinematic steering with a grip model that lets the rear slide in a drift,
// a boost gauge filled by drifting, boosts, simple vertical motion (jumps).
// Local frame: x forward, y left, z up, origin = center of the kart on the ground.
struct Kart
{
    struct Input
    {
        double throttle = 0.0;   // -1 (brake / reverse) .. 1
        double steer = 0.0;      // -1 (right) .. 1 (left)
        bool drift = false;      // drift key held
        bool boost = false;      // use a stored boost (edge triggered by the race)
    };

    // pose / motion
    double x = 0, y = 0, z = 0, heading = 0, pitch = 0;
    double vx = 0, vy = 0, r = 0, vz = 0;   // body frame forward / left, yaw rate, vertical
    bool airborne = false;
    double airTime = 0.0;

    // drifting / boost
    bool drifting = false;
    int driftDir = 0;
    double driftTime = 0.0;
    double counterTime = 0.0;
    double driftPower = 0.0;   // how deep the drift is: a short Shift tap = short drift, a long press = full drift
    bool prevDriftKey = false;
    double maxBeta = 0.0;      // deepest angle of the current drift (instant boost needs a real drift)
    double elastic = 0.0;      // "momentum" after a drift: turns in more easily for a moment
    double gauge = 0.0;      // 0..1 -> a stored boost when full
    int boosts = 0;          // stored boosts (max 2)
    double boostTime = 0.0;  // > 0: boosting
    int boostKind = 0;       // 1 stored boost / pad (orange flame), 2 instant boost (blue flame)
    // instant boost: right after a drift, a fresh press of the accelerator gives a short kick
    double instantWindow = 0.0;
    bool prevThrottle = false;
    int instantBoosts = 0;
    double lean = 0.0;       // visual body roll
    double leanRate = 0.0;
    double bodyPitch = 0.0, bodyPitchRate = 0.0;   // squat / dive on the seat springs
    double prevVx = 0.0;
    double steerShown = 0.0;

    // track position
    double s = 0.0, lat = 0.0;
    bool scraping = false;   // touching a barrier this step

    // tuning
    double maxSpeed = 55.0;      // [m/s] ~200 km/h
    double boostSpeed = 83.0;    // ~300 km/h
    double accel = 17.0;
    double grip = 1.0;           // AI skill / kart variation

    static constexpr double kWheelBase = 1.4;
    static constexpr double kRadius = 0.95;   // collision circle

    double speed() const;   // horizontal speed
    double slipAngle() const;
    void velocity(double& wx, double& wy) const;
    void applyWorldDv(double dvx, double dvy);
    // one fixed step; ground = road height under the kart, groundPitch its slope
    void step(double dt, const Input& in, double groundZ, double groundPitch, bool onPad);
    void toTransform(vtkTransform* t) const;
};

namespace KartShapes
{
struct Parts
{
    SceneBuilder::Grid body, driver, wheels, camera;
};
Parts build(int paint);
SceneBuilder::Grid buildMerged(int paint);   // AI karts / ghost: one mesh
constexpr double kCamera[3] = { 0.95, 0.0, 0.42 };   // front camera (local)
}
