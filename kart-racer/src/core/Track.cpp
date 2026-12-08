#include "Track.h"

#include <algorithm>
#include <cmath>

#include "Palette.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
using SceneBuilder::Grid;

double wrapAngle(double a)
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

// deterministic pseudo random numbers (same village every run)
struct Rng
{
    unsigned s;
    double next()
    {
        s = s * 1664525u + 1013904223u;
        return ((s >> 8) & 0xFFFFFF) / double(0xFFFFFF);
    }
};
}

const char* Track::pidNameKo(int pid)
{
    switch (pid)
    {
    case 1: return u8"카트 차체";
    case 2: return u8"드라이버 · 시트";
    case 3: return u8"바퀴";
    case 4: return u8"전방 카메라";
    case PidSurface: return u8"트랙 노면 (연석 · 출발선 · 부스터 패드)";
    case PidBarriers: return u8"방호벽";
    case PidViaduct: return u8"고가 상판 · 교각";
    case PidHouses: return u8"마을 집";
    case PidTrees: return u8"나무";
    case PidGate: return u8"출발 게이트";
    case PidGround: return u8"잔디 지면";
    case PidSky: return u8"구름 · 먼 언덕";
    case PidDecor: return u8"깃발 · 현수막 · 가로등 · 꽃밭";
    case 21: return u8"AI 카트 1 (파랑)";
    case 22: return u8"AI 카트 2 (초록)";
    case 23: return u8"AI 카트 3 (노랑)";
    default: return u8"";
    }
}

Track::Track()
{
    // control points (x, y, z): counter-clockwise loop with a figure-8 crossing
    const std::vector<std::array<double, 3>> P = {
        { -40, 0, 0 },     // 0  start line, village main street heading east
        { 40, 0, 0 },      // 1  under the bridge
        { 130, 0, 0 },     // 2
        { 190, 15, 0 },    // 3  hairpin (left)
        { 215, 55, 0 },    // 4
        { 195, 95, 0 },    // 5  exit -> boost pad
        { 150, 105, 1.5 }, // 6  ramp up
        { 100, 75, 5.0 },  // 7
        { 45, 10, 7.5 },   // 8  bridge over the start straight
        { 0, -55, 7.5 },   // 9
        { -50, -95, 7.2 }, // 10 long sweep on the viaduct above the village
        { -110, -100, 6.2 }, // 11
        { -160, -70, 4.2 },  // 12 descent
        { -185, -20, 2.0 },  // 13
        { -180, 30, 0.4 },   // 14
        { -140, 55, 0 },     // 15 jump ramp on the straight after this point
        { -95, 40, 0 },      // 16
        { -70, 12, 0 },      // 17 S into the start
    };
    // the layout is drawn at a small scale above; the circuit is 2.4x larger (~2.5 km) for 200-300 km/h
    constexpr double kScale = 2.4, kHeight = 1.35;
    std::vector<std::array<double, 3>> Pscaled = P;
    for (auto& p : Pscaled)
    {
        p[0] *= kScale;
        p[1] *= kScale;
        p[2] *= kHeight;
    }
    const auto& PP = Pscaled;
    const int n = static_cast<int>(PP.size());

    // centripetal Catmull-Rom (closed), dense samples
    std::vector<std::array<double, 3>> dense;
    std::vector<size_t> cpIndex;
    for (int i = 0; i < n; ++i)
    {
        const auto& p0 = PP[(i - 1 + n) % n];
        const auto& p1 = PP[i];
        const auto& p2 = PP[(i + 1) % n];
        const auto& p3 = PP[(i + 2) % n];
        auto knot = [](const std::array<double, 3>& a, const std::array<double, 3>& b) {
            return std::max(1e-3, std::sqrt(std::hypot(b[0] - a[0], b[1] - a[1])));
        };
        const double t0 = 0.0, t1 = t0 + knot(p0, p1), t2 = t1 + knot(p1, p2), t3 = t2 + knot(p2, p3);
        cpIndex.push_back(dense.size());
        const int steps = 200;
        for (int k = 0; k < steps; ++k)
        {
            const double t = t1 + (t2 - t1) * k / steps;
            std::array<double, 3> q;
            for (int c = 0; c < 3; ++c)
            {
                const double a1 = (t1 - t) / (t1 - t0) * p0[c] + (t - t0) / (t1 - t0) * p1[c];
                const double a2 = (t2 - t) / (t2 - t1) * p1[c] + (t - t1) / (t2 - t1) * p2[c];
                const double a3 = (t3 - t) / (t3 - t2) * p2[c] + (t - t2) / (t3 - t2) * p3[c];
                const double b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2;
                const double b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3;
                q[c] = (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2;
            }
            dense.push_back(q);
        }
    }
    // arc length (horizontal) and uniform resampling
    std::vector<double> acc(dense.size() + 1, 0.0);
    for (size_t i = 0; i < dense.size(); ++i)
    {
        const auto& a = dense[i];
        const auto& b = dense[(i + 1) % dense.size()];
        acc[i + 1] = acc[i] + std::hypot(b[0] - a[0], b[1] - a[1]);
    }
    m_length = acc.back();
    for (size_t idx : cpIndex)
        m_cpS.push_back(acc[idx]);
    const int N = static_cast<int>(m_length / m_ds);
    m_length = N * m_ds;
    m_x.resize(N);
    m_y.resize(N);
    m_z.resize(N);
    size_t j = 0;
    for (int i = 0; i < N; ++i)
    {
        const double s = i * m_ds * acc.back() / m_length;
        while (j + 1 < acc.size() - 1 && acc[j + 1] < s)
            ++j;
        const auto& a = dense[j];
        const auto& b = dense[(j + 1) % dense.size()];
        const double seg = std::max(1e-9, acc[j + 1] - acc[j]);
        const double t = std::clamp((s - acc[j]) / seg, 0.0, 1.0);
        m_x[i] = a[0] + (b[0] - a[0]) * t;
        m_y[i] = a[1] + (b[1] - a[1]) * t;
        m_z[i] = a[2] + (b[2] - a[2]) * t;
    }
    // gentle ramps: smooth the height (+- 18 m, two passes)
    for (int pass = 0; pass < 2; ++pass)
    {
        std::vector<double> z(N);
        const int w = static_cast<int>(40.0 / m_ds);
        for (int i = 0; i < N; ++i)
        {
            double sum = 0.0;
            for (int k = -w; k <= w; ++k)
                sum += m_z[(i + k + N) % N];
            z[i] = sum / (2 * w + 1);
        }
        m_z = z;
    }
    for (double& z : m_z)
        if (z < 0.08)
            z = 0.0;
    m_h.resize(N);
    m_k.resize(N);
    for (int i = 0; i < N; ++i)
    {
        const int a = (i - 1 + N) % N, b = (i + 1) % N;
        m_h[i] = std::atan2(m_y[b] - m_y[a], m_x[b] - m_x[a]);
    }
    for (int i = 0; i < N; ++i)
    {
        const int a = (i - 2 + N) % N, b = (i + 2) % N;
        m_k[i] = wrapAngle(m_h[b] - m_h[a]) / (4.0 * m_ds);
    }

    // boost pads: hairpin exit, on the viaduct before the bridge, after the jump
    m_pads.push_back({ m_cpS[5] + 12.0, 10.0, -4.0, 4.0 });
    m_pads.push_back({ m_cpS[10] - 60.0, 10.0, -3.0, 4.5 });
}

double Track::wrap(double s) const
{
    s = std::fmod(s, m_length);
    return s < 0.0 ? s + m_length : s;
}

double Track::diff(double a, double b) const
{
    double d = wrap(a - b);
    return d > 0.5 * m_length ? d - m_length : d;
}

int Track::index(double s, double& t) const
{
    const double f = wrap(s) / m_ds;
    const int i = static_cast<int>(std::floor(f));
    t = f - i;
    return i % static_cast<int>(m_x.size());
}

void Track::pose(double s, double& x, double& y, double& heading) const
{
    double t;
    const int i = index(s, t);
    const int j = (i + 1) % static_cast<int>(m_x.size());
    x = m_x[i] + (m_x[j] - m_x[i]) * t;
    y = m_y[i] + (m_y[j] - m_y[i]) * t;
    heading = m_h[i] + wrapAngle(m_h[j] - m_h[i]) * t;
}

void Track::point(double s, double lat, double& x, double& y) const
{
    double h;
    pose(s, x, y, h);
    x += -std::sin(h) * lat;
    y += std::cos(h) * lat;
}

double Track::baseZ(double s) const
{
    double t;
    const int i = index(s, t);
    const int j = (i + 1) % static_cast<int>(m_x.size());
    return m_z[i] + (m_z[j] - m_z[i]) * t;
}

double Track::surfaceZ(double s) const
{
    double z = baseZ(s);
    for (const auto& k : m_kickers)
    {
        const double d = diff(s, k.s);
        if (d >= 0.0 && d < k.len)
            z += k.height * d / k.len;
    }
    return z;
}

double Track::curvature(double s) const
{
    double t;
    const int i = index(s, t);
    const int j = (i + 1) % static_cast<int>(m_x.size());
    return m_k[i] + (m_k[j] - m_k[i]) * t;
}

double Track::grade(double s) const
{
    return (surfaceZ(s + 0.5) - surfaceZ(s - 0.5));
}

bool Track::onPad(double s, double lat) const
{
    for (const auto& p : m_pads)
    {
        const double d = diff(s, p.s);
        if (d >= 0.0 && d < p.len && lat >= p.lat0 && lat <= p.lat1)
            return true;
    }
    return false;
}

void Track::projectNear(double x, double y, double sHint, double window, double& s, double& lat) const
{
    const int N = static_cast<int>(m_x.size());
    const int c = static_cast<int>(std::lround(wrap(sHint) / m_ds));
    const int w = static_cast<int>(window / m_ds);
    int best = c % N;
    double bd = 1e18;
    for (int k = -w; k <= w; ++k)
    {
        const int i = ((c + k) % N + N) % N;
        const double d = (m_x[i] - x) * (m_x[i] - x) + (m_y[i] - y) * (m_y[i] - y);
        if (d < bd)
        {
            bd = d;
            best = i;
        }
    }
    const double dx = x - m_x[best], dy = y - m_y[best];
    const double tx = std::cos(m_h[best]), ty = std::sin(m_h[best]);
    s = wrap(best * m_ds + std::clamp(dx * tx + dy * ty, -m_ds, m_ds));
    lat = -dx * ty + dy * tx;
}

void Track::project(double x, double y, double zHint, double& s, double& lat) const
{
    const int N = static_cast<int>(m_x.size());
    int best = 0;
    double bd = 1e18;
    for (int i = 0; i < N; ++i)
    {
        const double d = (m_x[i] - x) * (m_x[i] - x) + (m_y[i] - y) * (m_y[i] - y);
        const double score = d + (d < (m_hw + 4) * (m_hw + 4) ? 25.0 * (m_z[i] - zHint) * (m_z[i] - zHint) : 1e6);
        if (score < bd)
        {
            bd = score;
            best = i;
        }
    }
    projectNear(x, y, best * m_ds, 3.0, s, lat);
}

void Track::bounds(double b[4]) const
{
    b[0] = *std::min_element(m_x.begin(), m_x.end());
    b[1] = *std::max_element(m_x.begin(), m_x.end());
    b[2] = *std::min_element(m_y.begin(), m_y.end());
    b[3] = *std::max_element(m_y.begin(), m_y.end());
}

bool Track::nearOtherLevel(double x, double y, double s, double minDist) const
{
    const int N = static_cast<int>(m_x.size());
    for (int i = 0; i < N; i += 2)
    {
        if (std::abs(diff(i * m_ds, s)) < 80.0)
            continue;
        if ((m_x[i] - x) * (m_x[i] - x) + (m_y[i] - y) * (m_y[i] - y) < minDist * minDist)
            return true;
    }
    return false;
}

// =====================================================================
// scene meshes
// =====================================================================
std::map<int, SceneBuilder::Grid> Track::buildScene() const
{
    std::map<int, Grid> out;
    const double L = m_length, hw = m_hw;
    const int nSeg = static_cast<int>(L / 2.0);
    auto sOf = [&](double u) { return L * u; };

    // ---- surface: asphalt, kerbs in the corners, checkered start line, boost pads, jump ramp stripes
    {
        const int ny = 12;
        out[PidSurface] = SceneBuilder::morphedHex(nSeg, ny, 1,
            [&](double u, double v, double w, double o[3]) {
                const double s = sOf(u), lat = -hw + 2.0 * hw * v;
                point(s, lat, o[0], o[1]);
                o[2] = surfaceZ(s) - 0.25 * (1.0 - w);
            },
            [&](int i, int j, int, double uc, double vc, double) {
                const double s = sOf(uc), lat = -hw + 2.0 * hw * vc;
                if (s < 2.0)
                    return int((i + j) % 2 ? Palette::Checker : Palette::LaneWhite);
                if (onPad(s, lat))
                    return int(Palette::BoostPad);
                for (const auto& k : m_kickers)
                {
                    const double d = diff(s, k.s);
                    if (d >= 0.0 && d < k.len)
                        return int((i % 2) ? Palette::KartYellow : Palette::Checker);
                }
                if ((j == 0 || j == ny - 1) && std::abs(curvature(s)) > 0.0035)
                    return int((i % 2) ? Palette::KerbRed : Palette::LaneWhite);
                return int(Palette::Asphalt);
            });
    }

    // ---- barriers: red / white blocks on the ground, concrete parapets on the viaduct
    {
        std::vector<Grid> walls;
        for (int side : { -1, 1 })
            walls.push_back(SceneBuilder::morphedHex(nSeg, 1, 1,
                [&, side](double u, double v, double w, double o[3]) {
                    const double s = sOf(u), lat = side * (hw + 0.05 + 0.5 * v);
                    point(s, lat, o[0], o[1]);
                    const double z0 = surfaceZ(s) - 0.25;
                    o[2] = z0 + (1.15 + (elevated(s) ? 0.15 : 0.0)) * w;
                },
                [&](int i, int, int, double uc, double, double) {
                    if (elevated(sOf(uc)))
                        return int(Palette::Concrete);
                    return int((i / 2) % 2 ? Palette::KerbRed : Palette::LaneWhite);
                }));
        out[PidBarriers] = SceneBuilder::merge(walls);
    }

    // ---- viaduct: deck under the elevated road + pillars down to the ground
    {
        std::vector<Grid> parts;
        const int N = static_cast<int>(m_x.size());
        std::vector<std::pair<double, double>> runs;
        double a = -1.0;
        for (int i = 0; i <= N; ++i)
        {
            const bool on = i < N && m_z[i] > 0.35;
            if (on && a < 0.0) a = i * m_ds;
            if (!on && a >= 0.0) { runs.push_back({ a, (i - 1) * m_ds }); a = -1.0; }
        }
        for (const auto& [s0, s1] : runs)
        {
            const int nx = std::max(1, static_cast<int>((s1 - s0) / 2.0));
            parts.push_back(SceneBuilder::morphedHex(nx, 2, 1,
                [&, s0 = s0, s1 = s1](double u, double v, double w, double o[3]) {
                    const double s = s0 + (s1 - s0) * u, lat = -(hw + 0.6) + 2.0 * (hw + 0.6) * v;
                    point(s, lat, o[0], o[1]);
                    o[2] = surfaceZ(s) - 1.15 + 0.9 * w;
                },
                [](int, int, int, double, double, double) { return int(Palette::Concrete); }));
            for (double s = s0 + 10.0; s < s1 - 6.0; s += 24.0)
            {
                const double z = baseZ(s);
                if (z < 1.6)
                    continue;
                double x, y, h;
                pose(s, x, y, h);
                if (nearOtherLevel(x, y, s, hw + 3.0))
                    continue;   // do not stand on the road below (the bridge over the start straight)
                parts.push_back(SceneBuilder::orientedBlock(x, y, h * 180.0 / kPi, 1.4, 4.2, -0.05, z - 1.15, 1, 2, 4,
                    [](int, int, int, double, double, double) { return int(Palette::Concrete); }));
            }
        }
        out[PidViaduct] = SceneBuilder::merge(parts);
    }

    // ---- village: houses beside the start straight and inside the loop below the viaduct
    std::vector<std::array<double, 2>> houses;
    {
        std::vector<Grid> parts;
        Rng rng{ 7u };
        double b[4];
        bounds(b);
        for (int attempt = 0; attempt < 16000 && houses.size() < 170; ++attempt)
        {
            const double x = b[0] - 30.0 + (b[1] - b[0] + 60.0) * rng.next();
            const double y = b[2] - 30.0 + (b[3] - b[2] + 60.0) * rng.next();
            // village area: around the start straight, the hairpin and inside the south loop
            const bool village = (y > -120.0 && y < 145.0 && x > -215.0 && x < 480.0) ||
                                 (x > -420.0 && x < -25.0 && y > -230.0 && y < 72.0);
            if (!village)
                continue;
            double s, lat;
            project(x, y, 0.0, s, lat);
            if (std::abs(lat) < hw + 6.5 || nearOtherLevel(x, y, s, hw + 6.5))
                continue;
            bool clash = false;
            for (const auto& o : houses)
                if (std::hypot(o[0] - x, o[1] - y) < 13.0)
                    clash = true;
            if (clash)
                continue;
            houses.push_back({ x, y });
            double tx, ty, th;
            pose(s, tx, ty, th);
            const double yaw = th * 180.0 / kPi + (rng.next() < 0.5 ? 0.0 : 90.0);
            const double lx = 7.0 + 3.0 * rng.next(), ly = 6.0 + 2.0 * rng.next();
            const double hgt = rng.next() < 0.35 ? 6.2 : 3.4;
            const int wall = rng.next() < 0.6 ? Palette::Stucco : Palette::Brick;
            const int roof = rng.next() < 0.6 ? Palette::Roof : Palette::RoofGray;
            const int floors = hgt > 4.0 ? 2 : 1;
            parts.push_back(SceneBuilder::orientedBlock(x, y, yaw, lx, ly, 0.0, hgt, 4, 3, floors * 2,
                [wall](int i, int j, int k, double, double, double) {
                    return int(k % 2 == 1 && (i == 1 || i == 2) && (j == 0 || j == 2) ? Palette::Window : wall);
                }));
            parts.push_back(SceneBuilder::gableRoof(x, y, yaw, lx + 0.6, ly + 0.6, hgt, 2.0, roof));
        }
        out[PidHouses] = SceneBuilder::merge(parts);
    }

    // ---- trees around the circuit
    {
        std::vector<std::array<double, 6>> crowns;
        std::vector<std::array<double, 3>> trunks;
        Rng rng{ 99u };
        double b[4];
        bounds(b);
        for (int attempt = 0; attempt < 30000 && crowns.size() < 650; ++attempt)
        {
            const double x = b[0] - 70.0 + (b[1] - b[0] + 140.0) * rng.next();
            const double y = b[2] - 70.0 + (b[3] - b[2] + 140.0) * rng.next();
            double s, lat;
            project(x, y, 0.0, s, lat);
            if (std::abs(lat) < hw + 5.0 || nearOtherLevel(x, y, s, hw + 5.0))
                continue;
            bool clash = false;
            for (const auto& o : houses)
                if (std::hypot(o[0] - x, o[1] - y) < 9.0)
                    clash = true;
            if (clash)
                continue;
            const double r = 1.8 + 1.4 * rng.next(), h = 2.2 + 1.5 * rng.next();
            crowns.push_back({ x, y, h + r * 0.9, r, r, r * 1.2 });
            trunks.push_back({ x, y, 1.3 });
        }
        out[PidTrees] = SceneBuilder::merge({ SceneBuilder::blobGroup(crowns, Palette::Leaf, 8),
                                              SceneBuilder::cylinderGroup(trunks, 0.25, 2.6, Palette::Trunk, 'Z', 8) });
    }

    // ---- start gate (checkered beam on two posts) and the jump ramp body
    {
        std::vector<Grid> parts;
        double x, y, h;
        pose(1.0, x, y, h);
        const double yaw = h * 180.0 / kPi;
        for (int side : { -1, 1 })
        {
            double px, py;
            point(1.0, side * (hw + 1.0), px, py);
            parts.push_back(SceneBuilder::orientedBlock(px, py, yaw, 0.7, 0.7, 0.0, 6.6, 1, 1, 4,
                [](int, int, int, double, double, double) { return int(Palette::Metal); }));
        }
        parts.push_back(SceneBuilder::orientedBlock(x, y, yaw + 90.0, 2.0 * hw + 2.8, 0.8, 5.6, 6.8, 16, 1, 2,
            [](int i, int, int k, double, double, double) { return int((i + k) % 2 ? Palette::Checker : Palette::LaneWhite); }));
        for (const auto& k : m_kickers)
        {
            const int nx = std::max(2, static_cast<int>(k.len / 1.0));
            parts.push_back(SceneBuilder::morphedHex(nx, 2, 1,
                [&, k](double u, double v, double w, double o[3]) {
                    const double s = k.s + k.len * u, lat = -hw + 2.0 * hw * v;
                    point(s, lat, o[0], o[1]);
                    o[2] = (surfaceZ(s) - 0.24) * w;
                },
                [](int i, int, int, double, double, double) { return int(i % 2 ? Palette::KartYellow : Palette::Checker); }));
        }
        out[PidGate] = SceneBuilder::merge(parts);
    }

    // ---- sky: soft clouds, a ring of distant hills
    {
        std::vector<std::array<double, 6>> clouds, hills;
        Rng rng{ 31u };
        double b[4];
        bounds(b);
        const double cx = 0.5 * (b[0] + b[1]), cy = 0.5 * (b[2] + b[3]);
        for (int c = 0; c < 26; ++c)
        {
            const double a = 6.2832 * rng.next(), r = 300.0 + 900.0 * rng.next();
            const double x = cx + r * std::cos(a), y = cy + r * std::sin(a), z = 75.0 + 55.0 * rng.next();
            const int puffs = 3 + static_cast<int>(4 * rng.next());
            for (int p = 0; p < puffs; ++p)
            {
                const double s = 9.0 + 9.0 * rng.next();
                clouds.push_back({ x + (p - puffs * 0.5) * 11.0, y + 8.0 * (rng.next() - 0.5), z + 4.0 * rng.next(), s * 1.3, s, s * 0.6 });
            }
        }
        for (int h = 0; h < 30; ++h)
        {
            const double a = 6.2832 * h / 30.0 + 0.1 * rng.next(), r = 1400.0 + 250.0 * rng.next();
            const double s = 200.0 + 150.0 * rng.next();
            hills.push_back({ cx + r * std::cos(a), cy + r * std::sin(a), -s * 0.55, s * 1.4, s * 1.4, s * (0.55 + 0.35 * rng.next()) });
        }
        out[PidSky] = SceneBuilder::merge({ SceneBuilder::blobGroup(clouds, Palette::Helmet, 10),
                                            SceneBuilder::blobGroup(hills, Palette::LeafDark, 14) });
    }

    // ---- decoration: pennant flags along the straights, banners over the track, village street lamps
    {
        std::vector<Grid> parts;
        const int flagColors[5] = { Palette::KartRed, Palette::KartYellow, Palette::KartBlue, Palette::KartGreen, Palette::LaneWhite };
        int fc = 0;
        for (double s = 20.0; s < L - 10.0; s += 40.0)
        {
            if (elevated(s) || std::abs(curvature(s)) > 0.004)
                continue;
            for (int side : { -1, 1 })
            {
                double x, y;
                point(s, side * (hw + 1.6), x, y);
                if (nearOtherLevel(x, y, s, hw + 2.0))
                    continue;
                double tx, ty, th;
                pose(s, tx, ty, th);
                parts.push_back(SceneBuilder::cylinderGroup({ { x, y, 2.6 } }, 0.07, 5.2, Palette::Metal, 'Z', 8));
                // the flag: a thin panel hanging from the top, toward the track
                const int col = flagColors[fc++ % 5];
                double fx, fy;
                point(s, side * (hw + 1.0), fx, fy);
                parts.push_back(SceneBuilder::orientedBlock(fx, fy, th * 180.0 / kPi, 0.05, 1.1, 3.6, 5.1, 1, 2, 2,
                    [col](int, int, int, double, double, double) { return col; }));
            }
        }
        // banners across the track (own design: color stripes) at three places
        for (double s : { L * 0.12, L * 0.62, L * 0.86 })
        {
            double x, y, h;
            pose(s, x, y, h);
            const double z = surfaceZ(s);
            for (int side : { -1, 1 })
            {
                double px, py;
                point(s, side * (hw + 0.9), px, py);
                parts.push_back(SceneBuilder::orientedBlock(px, py, h * 180.0 / kPi, 0.35, 0.35, z - 0.2, z + 5.6, 1, 1, 3,
                    [](int, int, int, double, double, double) { return int(Palette::Metal); }));
            }
            parts.push_back(SceneBuilder::orientedBlock(x, y, h * 180.0 / kPi + 90.0, 2.0 * hw + 1.6, 0.25, z + 4.2, z + 5.4, 12, 1, 2,
                [](int i, int, int k, double, double, double) {
                    static const int c[4] = { Palette::KartBlue, Palette::LaneWhite, Palette::KartYellow, Palette::LaneWhite };
                    return k == 1 ? c[i % 4] : int(Palette::KartRed);
                }));
        }
        // street lamps along the village street (both sides of the start straight)
        for (double s = 30.0; s < L; s += 46.0)
        {
            if (elevated(s))
                continue;
            double x, y;
            point(s, (static_cast<int>(s / 46.0) % 2 ? 1 : -1) * (hw + 2.4), x, y);
            if (nearOtherLevel(x, y, s, hw + 2.5))
                continue;
            parts.push_back(SceneBuilder::cylinderGroup({ { x, y, 2.2 } }, 0.09, 4.4, Palette::Suit, 'Z', 8));
            parts.push_back(SceneBuilder::blobGroup({ { x, y, 4.6, 0.32, 0.32, 0.36 } }, Palette::Lamp, 8));
        }
        // flower beds beside the houses
        {
            std::vector<std::array<double, 6>> flowers[3];
            Rng rng{ 57u };
            for (const auto& hpos : houses)
                for (int f = 0; f < 3; ++f)
                {
                    const double a = 6.2832 * rng.next();
                    flowers[f].push_back({ hpos[0] + 6.0 * std::cos(a), hpos[1] + 6.0 * std::sin(a), 0.25, 0.9, 0.9, 0.35 });
                }
            parts.push_back(SceneBuilder::blobGroup(flowers[0], Palette::KerbRed, 6));
            parts.push_back(SceneBuilder::blobGroup(flowers[1], Palette::KartYellow, 6));
            parts.push_back(SceneBuilder::blobGroup(flowers[2], Palette::LeafLight, 6));
        }
        out[PidDecor] = SceneBuilder::merge(parts);
    }

    // ---- ground
    {
        double b[4];
        bounds(b);
        out[PidGround] = SceneBuilder::rect(b[0] - 900.0, b[1] + 900.0, b[2] - 900.0, b[3] + 900.0, -0.06, Palette::Grass);
    }
    return out;
}
