#pragma once

#include <array>
#include <map>
#include <vector>

#include "SceneBuilder.h"

// One closed kart circuit (original layout): a village main street with the start line, a hairpin,
// a ramp up to an elevated loop that crosses over the start straight on a bridge, a long sweeping
// curve on the viaduct above the village, a descent, a jump ramp and an S back to the start.
//
// Frame: x east, y north, z up. s = distance along the centerline in the race direction (0 = start
// line), lat = lateral offset, + = to the LEFT of the race direction.
class Track
{
public:
    // PIDs of the scene (the karts use 1..4 and 21..)
    enum Pid
    {
        PidSurface = 5,    // asphalt, kerbs, start line, boost pads
        PidBarriers = 6,   // walls along both edges
        PidViaduct = 7,    // elevated deck + pillars
        PidHouses = 8,     // village
        PidTrees = 9,
        PidGate = 10,      // start gate, jump ramp boards
        PidGround = 11,
        PidSky = 12,       // clouds, distant hills
        PidDecor = 13,     // flags, banners, street lamps, flower beds
    };
    static const char* pidNameKo(int pid);

    struct Pad { double s, len, lat0, lat1; };          // boost pad
    struct Kicker { double s, len, height; };           // jump ramp: rises over len, then drops

    Track();

    double length() const { return m_length; }
    double halfWidth() const { return m_hw; }

    // centerline at s (wraps)
    void pose(double s, double& x, double& y, double& heading) const;
    void point(double s, double lat, double& x, double& y) const;
    double surfaceZ(double s) const;      // road height (with the jump ramp)
    double curvature(double s) const;     // + = left turn
    double grade(double s) const;
    bool elevated(double s) const { return baseZ(s) > 0.35; }

    double wrap(double s) const;
    double diff(double a, double b) const;   // a - b in (-L/2, L/2]

    // nearest centerline sample around sHint (+- window): handles the bridge crossing
    void projectNear(double x, double y, double sHint, double window, double& s, double& lat) const;
    // global search; among overlapping levels the one closest to zHint
    void project(double x, double y, double zHint, double& s, double& lat) const;

    const std::vector<Pad>& pads() const { return m_pads; }
    const std::vector<Kicker>& kickers() const { return m_kickers; }
    bool onPad(double s, double lat) const;

    // scene meshes per PID
    std::map<int, SceneBuilder::Grid> buildScene() const;

    // centerline polyline for the minimap
    const std::vector<double>& xs() const { return m_x; }
    const std::vector<double>& ys() const { return m_y; }
    void bounds(double b[4]) const;

private:
    double baseZ(double s) const;   // without the kicker
    int index(double s, double& t) const;
    bool nearOtherLevel(double x, double y, double s, double minDist) const;

    double m_hw = 8.0;
    double m_ds = 0.5;
    double m_length = 0.0;
    std::vector<double> m_x, m_y, m_z, m_h, m_k;
    std::vector<double> m_cpS;   // station of every control point
    std::vector<Pad> m_pads;
    std::vector<Kicker> m_kickers;
};
