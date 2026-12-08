#include "Kart.h"

#include <algorithm>
#include <cmath>

#include <vtkTransform.h>

#include "Palette.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;
}

double Kart::speed() const { return std::hypot(vx, vy); }

double Kart::slipAngle() const { return std::atan2(vy, std::max(1.0, std::abs(vx))); }

void Kart::velocity(double& wx, double& wy) const
{
    const double c = std::cos(heading), s = std::sin(heading);
    wx = vx * c - vy * s;
    wy = vx * s + vy * c;
}

void Kart::applyWorldDv(double dvx, double dvy)
{
    const double c = std::cos(heading), s = std::sin(heading);
    vx += dvx * c + dvy * s;
    vy += -dvx * s + dvy * c;
}

void Kart::step(double dt, const Input& in, double groundZ, double groundPitch, bool onPad)
{
    (void)groundZ;
    if (onPad && boostTime < 1.2)
    {
        boostTime = 1.2;
        boostKind = 1;
    }
    if (in.boost && boosts > 0 && boostTime < 0.3)
    {
        --boosts;
        boostTime = 2.85;   // ~2.8-2.9 s like the genre's boosters
        boostKind = 1;
    }
    // instant boost window after a drift: the accelerator must be pressed again (not just held)
    const bool throttleOn = in.throttle > 0.0;
    if (instantWindow > 0.0)
    {
        instantWindow -= dt;
        if (throttleOn && !prevThrottle)
        {
            instantWindow = 0.0;
            if (boostTime < 0.9)
            {
                boostTime = 0.9;
                boostKind = 2;
            }
            ++instantBoosts;
        }
    }
    prevThrottle = throttleOn;
    const bool boosting = boostTime > 0.0;
    if (boostTime > 0.0)
        boostTime -= dt;
    else
        boostKind = 0;
    const double vmax = boosting ? boostSpeed : maxSpeed;

    // ---- longitudinal (only with the wheels on the ground)
    if (!airborne)
    {
        double a;
        if (in.throttle > 0.0)
        {
            a = vx < vmax ? accel * in.throttle * (1.0 - std::max(0.0, vx) / vmax) + (boosting ? 22.0 : 0.0) : -6.0;
            if (vx < 0.0)
                a += 10.0;   // braking out of reverse
        }
        else if (in.throttle < 0.0)
            a = vx > 0.5 ? -28.0 * -in.throttle : (vx > -10.0 ? -7.0 : 0.0);
        else
            a = vx > 0.2 ? -1.2 - 0.03 * vx : (vx < -0.2 ? 1.5 : -vx / dt);   // rolling + air: it coasts far
        a -= kG * std::sin(groundPitch) * 0.6;   // uphill slower, downhill faster
        vx += a * dt;
        vx = std::clamp(vx, -7.0, boostSpeed + 4.0);
    }

    // ---- drifting (as in the genre): Shift + a direction starts it, the LENGTH of the Shift press sets how
    // deep it goes (short tap = short drift, long press = full drift). Releasing Shift does not end it: the
    // kart keeps sliding. It ends when the tires catch it again (no key: quickly; corner key held / tapped:
    // the slide is dragged on; opposite key: caught hard) or when the speed has come back (escape).
    const bool driftKeyEdge = in.drift && !prevDriftKey;
    prevDriftKey = in.drift;
    if (!drifting && in.drift && std::abs(in.steer) > 0.2 && vx > 15.0 && !airborne &&
        (driftKeyEdge || std::abs(in.steer) > 0.2))
    {
        drifting = true;
        driftDir = in.steer > 0.0 ? 1 : -1;
        driftTime = 0.0;
        driftPower = 0.35;
        maxBeta = 0.0;
        counterTime = 0.0;
    }
    // Shift pressed again during a drift: opposite direction = cut over into a drift the other way,
    // same direction = deeper again
    if (drifting && driftKeyEdge && std::abs(in.steer) > 0.2)
    {
        const int dir = in.steer > 0.0 ? 1 : -1;
        if (dir != driftDir)
        {
            driftDir = dir;
            driftPower = std::max(0.35, driftPower * 0.7);
            driftTime = 0.0;
            maxBeta = 0.0;
            counterTime = 0.0;
        }
        else
            driftPower = std::min(1.0, driftPower + 0.25);
    }
    if (drifting)
    {
        const double into = in.steer * driftDir;   // +1 corner side, -1 opposite (counter)
        if (in.drift)
            driftPower = std::min(1.0, driftPower + 1.6 * dt);   // holding Shift = a deeper (full) drift
        else if (into > 0.2)
            driftPower -= 0.22 * dt;   // dragging: the corner key keeps the slide going
        else if (into < -0.2)
            driftPower -= 2.8 * dt;    // caught with the opposite key
        else
            driftPower -= 0.9 * dt;    // nothing pressed: the tires grip again
        if (into < -0.2)
            counterTime += dt;
        else
            counterTime = 0.0;
        const bool caught = driftPower <= 0.05 || (counterTime > 0.12 && std::abs(slipAngle()) < 0.10);
        const bool escaped = !in.drift && driftTime > 0.4 && vx > maxSpeed * 0.97 && into <= 0.2;
        if (caught || escaped || vx < 10.0)
        {
            drifting = false;
            if (driftTime > 0.35 && maxBeta > 0.30)
                instantWindow = 0.45;   // deep enough: release and press the accelerator again
            elastic = 0.6;
        }
    }

    // ---- steering / grip
    const double maxSteer = 0.62 / (1.0 + std::abs(vx) / 45.0);
    bool slid = false;
    if (elastic > 0.0)
        elastic = std::max(0.0, elastic - dt);   // ~35 deg slow, ~16 deg at 200 km/h
    double latGrip;
    if (airborne)
    {
        r *= std::exp(-0.6 * dt);
        latGrip = 0.0;
    }
    else if (drifting)
    {
        // a real slide ("dragging"): the momentum (direction of travel) bends only slowly under the
        // sliding tires while the body keeps an angle to it and is carried sideways through the corner.
        // into the corner = deeper angle (~40 deg), neutral = holds ~26 deg, counter-steer = straightens up
        double wx, wy;
        velocity(wx, wy);
        double spd = std::hypot(wx, wy);
        double vang = std::atan2(wy, wx);
        const double beta = std::remainder(heading - vang, 2.0 * kPi);   // + = nose left of the motion
        const double into = in.steer * driftDir;                          // +1 into the corner, -1 counter
        const double keyF = into > 0.2 ? 1.15 : (into < -0.2 ? 0.25 : 0.8);
        const double betaT = driftDir * std::clamp((0.15 + 0.62 * driftPower) * keyF, 0.04, 0.80);
        const double aTurn = (into < -0.2 ? 8.0 : 32.0 + 16.0 * std::max(0.0, into)) * std::clamp(std::abs(beta) / 0.35, 0.45, 1.0);
        const double wPath = driftDir * aTurn / std::max(spd, 6.0);
        vang += wPath * dt;
        // the body is not aligned with the motion: the more it is turned away, the more speed is lost
        spd = std::max(0.0, spd - (1.2 + 9.0 * std::sin(beta) * std::sin(beta)) * dt);
        maxBeta = std::max(maxBeta, std::abs(beta));
        r = wPath + 3.2 * std::remainder(betaT - beta, 2.0 * kPi);
        heading += r * dt;
        const double rel = std::remainder(vang - heading, 2.0 * kPi);
        vx = spd * std::cos(rel);
        vy = spd * std::sin(rel);
        slid = true;
        latGrip = 0.0;
        driftTime += dt;
        // charges most at the start of a drift: several short drifts fill it faster than one long one
        gauge += dt * 0.85 * std::clamp(std::abs(beta) / 0.3, 0.0, 1.0) * std::clamp(spd / 30.0, 0.0, 1.2) *
                 std::exp(-driftTime / 1.3) * (1.0 + 0.5 * elastic);
    }
    else
    {
        // the tires hold about 1.8 g sideways (arcade kart)
        const double cap = 40.0 * grip / std::max(3.0, std::abs(vx));   // ~4 g arcade grip
        const double boostTurn = 1.0 + 0.45 * elastic / 0.6;   // drift momentum fading out
        const double rT = std::clamp(vx / kWheelBase * std::tan(in.steer * maxSteer) * boostTurn, -cap * boostTurn, cap * boostTurn);
        r += (rT - r) * std::min(1.0, 9.0 * dt);   // the body needs a moment to start / stop turning
        latGrip = 11.0 * grip;                     // firm, a little slide out of the turns (inertia)
    }
    if (gauge >= 1.0)
    {
        if (boosts < 2)
        {
            ++boosts;
            gauge -= 1.0;
        }
        else
            gauge = 1.0;
    }

    // the body turns, the velocity stays in the world: the sideways part is what the tires must kill
    if (!slid)
    {
        heading += r * dt;
        const double nvx = vx + vy * r * dt, nvy = vy - vx * r * dt;
        vx = nvx;
        vy = nvy * std::exp(-latGrip * dt);
    }

    double wx, wy;
    velocity(wx, wy);
    x += wx * dt;
    y += wy * dt;

    // visuals
    // body on its springs (~1.4 Hz, a little bouncy): leans out of corners, squats when accelerating,
    // dives when braking
    const double leanT = std::clamp(-(vy * 0.02 + r * vx * 0.005), -0.16, 0.16);
    leanRate += dt * (80.0 * (leanT - lean) - 17.0 * leanRate);   // nearly critically damped
    lean += leanRate * dt;
    const double ax = (vx - prevVx) / dt;
    prevVx = vx;
    const double pitchT = std::clamp(0.0035 * ax, -0.07, 0.07);
    bodyPitchRate += dt * (80.0 * (pitchT - bodyPitch) - 17.0 * bodyPitchRate);
    bodyPitch += bodyPitchRate * dt;
    steerShown += (in.steer - steerShown) * std::min(1.0, 10.0 * dt);
}

void Kart::toTransform(vtkTransform* t) const
{
    t->Identity();
    t->PostMultiply();
    t->Translate(0.0, 0.0, -0.3);
    t->RotateX(lean * 180.0 / kPi);
    t->Translate(0.0, 0.0, 0.3);
    t->RotateY(-(pitch + bodyPitch) * 180.0 / kPi);
    t->RotateZ(heading * 180.0 / kPi);
    t->Translate(x, y, z);
}

// =====================================================================
// meshes (hexahedral, like the example's vehicle)
// =====================================================================
namespace KartShapes
{
using SceneBuilder::Grid;

namespace
{
double halfWidth(double x)
{
    if (x < -0.3) return 0.62;
    if (x < 0.55) return 0.62 - 0.12 * (x + 0.3) / 0.85;
    return 0.50 - 0.28 * std::min(1.0, (x - 0.55) / 0.55);
}
double top(double x)
{
    if (x < -0.55) return 0.50;
    if (x < -0.45) return 0.50 - 0.24 * (x + 0.55) / 0.10;
    if (x < 0.30) return 0.26;
    return 0.36 - 0.14 * std::min(1.0, (x - 0.30) / 0.80);
}
}

Parts build(int paint)
{
    Parts p;
    p.body = SceneBuilder::merge({
        SceneBuilder::morphedHex(28, 10, 4,
            [](double u, double v, double w, double o[3]) {
                const double x = -1.0 + 2.1 * u;
                const double hw = halfWidth(x);
                // rounded cross-section: the sides pull in toward the top edge
                const double yy = (v - 0.5) * 2.0;
                const double round = 1.0 - 0.28 * w * w;
                o[0] = x;
                o[1] = yy * hw * round;
                const double t = top(x) - 0.09;
                o[2] = 0.09 + t * w * (1.0 - 0.18 * yy * yy * w);
            },
            [paint](int i, int j, int k, double, double, double) {
                if (k == 0) return int(Palette::Trim);
                if (i >= 18 && (j == 4 || j == 5)) return int(Palette::LaneWhite);   // racing stripe
                return paint;
            }),
        SceneBuilder::hexBlock({ -1.12, -0.6, 0.10 }, { -0.98, 0.6, 0.26 }, 1, 4, 1, Palette::Trim),   // rear bumper
        SceneBuilder::hexBlock({ 1.06, -0.42, 0.08 }, { 1.16, 0.42, 0.20 }, 1, 4, 1, Palette::Trim),   // front bumper
        SceneBuilder::hexBlock({ -1.02, -0.52, 0.70 }, { -0.82, 0.52, 0.75 }, 1, 4, 1, paint),         // rear wing
        SceneBuilder::hexBlock({ -0.98, -0.40, 0.48 }, { -0.90, -0.34, 0.70 }, 1, 1, 1, Palette::Trim),
        SceneBuilder::hexBlock({ -0.98, 0.34, 0.48 }, { -0.90, 0.40, 0.70 }, 1, 1, 1, Palette::Trim),
    });
    p.driver = SceneBuilder::merge({
        SceneBuilder::hexBlock({ -0.64, -0.26, 0.26 }, { -0.52, 0.26, 0.80 }, 1, 2, 2, Palette::Trim),   // seat back
        SceneBuilder::hexBlock({ -0.52, -0.21, 0.26 }, { -0.20, 0.21, 0.80 }, 2, 2, 2, Palette::Suit),   // torso
        SceneBuilder::hexBlock({ -0.28, -0.29, 0.56 }, { 0.12, -0.19, 0.66 }, 2, 1, 1, Palette::Suit),   // arms
        SceneBuilder::hexBlock({ -0.28, 0.19, 0.56 }, { 0.12, 0.29, 0.66 }, 2, 1, 1, Palette::Suit),
        SceneBuilder::hexBlock({ -0.20, -0.18, 0.26 }, { 0.45, 0.18, 0.40 }, 2, 2, 1, Palette::Suit),   // legs
        SceneBuilder::cylinderGroup({ { 0.16, 0.0, 0.63 } }, 0.15, 0.04, Palette::Trim, 'X', 18),       // steering wheel
        SceneBuilder::blobGroup({ { -0.36, 0.0, 0.98, 0.17, 0.16, 0.18 } }, Palette::Helmet, 20),
        SceneBuilder::blobGroup({ { -0.23, 0.0, 0.99, 0.07, 0.13, 0.07 } }, Palette::Glass, 14),
    });
    p.wheels = SceneBuilder::merge({
        SceneBuilder::cylinderGroup({ { 0.72, 0.62, 0.17 }, { 0.72, -0.62, 0.17 } }, 0.17, 0.16, Palette::Tire, 'Y', 32),
        SceneBuilder::cylinderGroup({ { 0.72, 0.62, 0.17 }, { 0.72, -0.62, 0.17 } }, 0.10, 0.17, Palette::Rim, 'Y', 24),
        SceneBuilder::cylinderGroup({ { -0.70, 0.64, 0.20 }, { -0.70, -0.64, 0.20 } }, 0.20, 0.26, Palette::Tire, 'Y', 32),
        SceneBuilder::cylinderGroup({ { -0.70, 0.64, 0.20 }, { -0.70, -0.64, 0.20 } }, 0.12, 0.27, Palette::Rim, 'Y', 24),
    });
    p.camera = SceneBuilder::merge({
        SceneBuilder::hexBlock({ 0.86, -0.07, 0.34 }, { 0.98, 0.07, 0.46 }, 1, 1, 1, Palette::Trim),
        SceneBuilder::cylinderGroup({ { 0.99, 0.0, 0.40 } }, 0.04, 0.03, Palette::Glass, 'X', 12),
    });
    return p;
}

Grid buildMerged(int paint)
{
    const Parts p = build(paint);
    return SceneBuilder::merge({ p.body, p.driver, p.wheels, p.camera });
}
}
