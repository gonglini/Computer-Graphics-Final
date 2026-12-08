#include "Race.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "Palette.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;

double wrapAngle(double a)
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

std::string fmtTime(double t)
{
    char b[32];
    const int m = static_cast<int>(t / 60.0);
    std::snprintf(b, sizeof b, "%d:%05.2f", m, t - 60.0 * m);
    return b;
}
}

Race::Race() { reset(); }

void Race::reset(int aiCount)
{
    struct Def { int pid, paint; const char* name; double skill, offset, s, lat; };
    // starting grid behind the line, staggered (the player starts third)
    const Def defs[4] = {
        { 1, Palette::KartRed, u8"나", 1.0, 0.0, -12.0, 3.2 },
        { 21, Palette::KartBlue, u8"블루", 0.97, -1.4, -6.0, -3.2 },
        { 22, Palette::KartGreen, u8"그린", 0.93, 1.2, -18.0, -3.2 },
        { 23, Palette::KartYellow, u8"옐로", 0.90, 0.0, -24.0, 3.2 },
    };
    karts.clear();
    for (int i = 0; i <= std::clamp(aiCount, 0, 3); ++i)
    {
        Entry e;
        const Def& d = defs[i];
        e.pid = d.pid;
        e.paint = d.paint;
        e.nameKo = d.name;
        e.ai = i > 0;
        e.skill = d.skill;
        e.lineOffset = d.offset;
        Kart& k = e.kart;
        track.point(d.s, d.lat, k.x, k.y);
        double hx, hy;
        track.pose(d.s, hx, hy, k.heading);
        k.s = track.wrap(d.s);
        k.lat = d.lat;
        k.z = track.surfaceZ(d.s);
        k.grip = i == 0 ? 1.0 : 0.96 + 0.04 * d.skill;
        k.maxSpeed = i == 0 ? 55.0 : 55.0 * (0.94 + 0.06 * d.skill);
        e.dist = d.s;
        karts.push_back(e);
    }
    state = State::Countdown;
    time = -3.0;
    m_rec.clear();
    m_recClock = 0.0;
    m_finishedCount = 0;
    message.clear();
    messageTime = -100.0;
}

void Race::post(const std::string& m)
{
    message = m;
    messageTime = time;
}

int Race::placeOf(int i) const
{
    int place = 1;
    const Entry& me = karts[i];
    for (size_t j = 0; j < karts.size(); ++j)
    {
        if (static_cast<int>(j) == i)
            continue;
        const Entry& o = karts[j];
        if (me.finished || o.finished)
        {
            if (o.finished && (!me.finished || o.finishTime < me.finishTime))
                ++place;
        }
        else if (o.dist > me.dist)
            ++place;
    }
    return place;
}

bool Race::ghostPose(double lapTime, double out[5]) const
{
    if (ghost.size() < 2 || lapTime < ghost.front().t || lapTime > ghost.back().t)
        return false;
    auto it = std::lower_bound(ghost.begin(), ghost.end(), lapTime,
                               [](const GhostSample& g, double t) { return g.t < t; });
    if (it == ghost.begin())
        it = ghost.begin() + 1;
    const GhostSample& b = *it;
    const GhostSample& a = *(it - 1);
    const double f = std::clamp((lapTime - a.t) / std::max(1e-4f, b.t - a.t), 0.0, 1.0);
    out[0] = a.x + (b.x - a.x) * f;
    out[1] = a.y + (b.y - a.y) * f;
    out[2] = a.z + (b.z - a.z) * f;
    out[3] = a.h + wrapAngle(b.h - a.h) * f;
    out[4] = a.p + (b.p - a.p) * f;
    return true;
}

// ---------------------------------------------------------------- AI driver
Kart::Input Race::aiInput(int i) const
{
    const Entry& e = karts[i];
    const Kart& k = e.kart;
    const double hw = track.halfWidth();
    const double v = std::max(0.0, k.vx);
    Kart::Input in;

    // racing line: toward the inside of the coming corner, each driver a little different
    double kAhead = 0.0;
    for (double d = 15.0; d <= 75.0; d += 10.0)
        kAhead += track.curvature(k.s + d) / 7.0;
    double latT = std::clamp(kAhead * 260.0 + e.lineOffset, -hw + 2.8, hw - 2.8);
    // do not drive into the kart ahead: pass beside it
    for (size_t j = 0; j < karts.size(); ++j)
    {
        if (static_cast<int>(j) == i)
            continue;
        const Kart& o = karts[j].kart;
        const double ahead = track.diff(o.s, k.s);
        if (ahead > 0.0 && ahead < 16.0 && std::abs(o.lat - latT) < 2.2 && std::abs(o.z - k.z) < 1.5)
            latT = o.lat > 0.0 ? std::max(-hw + 1.7, o.lat - 2.6) : std::min(hw - 1.7, o.lat + 2.6);
    }

    // pure pursuit
    const double Ld = 6.0 + 0.40 * v;
    double tx, ty;
    track.point(k.s + Ld, latT, tx, ty);
    const double alpha = wrapAngle(std::atan2(ty - k.y, tx - k.x) - k.heading);
    const double delta = std::atan(2.0 * Kart::kWheelBase * std::sin(alpha) / std::hypot(tx - k.x, ty - k.y));
    const double maxSteer = 0.62 / (1.0 + v / 45.0);
    in.steer = std::clamp(delta / maxSteer, -1.0, 1.0);

    // speed: what the tires can hold in the coming corners (braking 9 m/s^2)
    const double aLat = 40.0 * e.skill;
    double vT = k.boostTime > 0.0 ? k.boostSpeed : k.maxSpeed;
    double sharp = 0.0;
    for (double d = 0.0; d <= 160.0; d += 8.0)
    {
        const double kk = std::abs(track.curvature(k.s + d));
        sharp = std::max(sharp, kk);
        if (kk > 1e-3)
            vT = std::min(vT, std::sqrt(aLat / kk + 2.0 * 18.0 * d));
    }
    in.throttle = v < vT - 0.6 ? 1.0 : (v > vT + 2.0 ? -0.7 : 0.35);

    // drift through the sharp corners (fills the gauge), boost on the straights
    const double kNear = track.curvature(k.s + 14.0);
    in.drift = std::abs(kNear) > 0.008 && v > 25.0 && (kNear > 0.0) == (in.steer >= 0.0);
    if (in.drift && !k.drifting)
        in.steer = std::copysign(std::max(0.4, std::abs(in.steer)), kNear);   // a clear turn-in starts the drift
    if (k.drifting)
    {
        // hold Shift a little longer on sharp corners (full drift), then drag it with the corner key
        in.drift = k.driftPower < std::clamp(std::abs(kNear) * 90.0, 0.4, 1.0);
        if (std::abs(track.curvature(k.s + 6.0)) > 0.0035)
            in.steer = std::copysign(std::max(0.3, std::abs(in.steer)), static_cast<double>(k.driftDir));
    }
    // near the wall or the corner is over: catch the slide with the opposite key
    if (k.drifting && (k.lat * k.driftDir > hw - 3.2 || k.lat * k.driftDir < -hw + 2.2 || std::abs(track.curvature(k.s + 6.0)) < 0.0025))
    {
        in.drift = false;
        in.steer = -0.6 * k.driftDir;
    }
    // stuck against a barrier: reverse out with the wheel turned the other way
    if (e.recoverTime > 0.0)
    {
        in.throttle = -1.0;
        in.steer = alpha > 0.0 ? -1.0 : 1.0;
        in.drift = false;
        in.boost = false;
    }
    in.boost = k.boosts > 0 && sharp < 0.005;
    // instant boost after a drift: lift for a moment, then press again (the better drivers do it)
    if (k.instantWindow > 0.0 && e.skill > 0.92 && in.throttle > 0.0)
        in.throttle = k.instantWindow > 0.3 ? 0.0 : 1.0;
    return in;
}

// ---------------------------------------------------------------- physics around the kart
void Race::vertical(Entry& e, double dt)
{
    // the karts always follow the road surface (ramps, viaduct); no flights
    Kart& k = e.kart;
    double x, y, h;
    track.pose(k.s, x, y, h);
    const double gp = std::atan(track.grade(k.s) * std::cos(wrapAngle(k.heading - h)));
    k.z = track.surfaceZ(k.s);
    k.vz = 0.0;
    k.airborne = false;
    k.pitch += (gp - k.pitch) * std::min(1.0, 15.0 * dt);
}

void Race::barriers(Entry& e)
{
    Kart& k = e.kart;
    const double lim = track.halfWidth() - 0.72;
    k.scraping = false;
    if (std::abs(k.lat) <= lim)
        return;
    const double side = k.lat > 0.0 ? 1.0 : -1.0;
    double x, y, h;
    track.pose(k.s, x, y, h);
    const double nx = -std::sin(h) * side, ny = std::cos(h) * side;   // toward the wall
    const double excess = std::abs(k.lat) - lim;
    k.x -= nx * excess;
    k.y -= ny * excess;
    k.lat = side * lim;
    double wx, wy;
    k.velocity(wx, wy);
    const double vn = wx * nx + wy * ny;
    if (vn > 0.0)
    {
        // bounce off a little, lose some speed along the wall (friction)
        k.applyWorldDv(-1.25 * vn * nx, -1.25 * vn * ny);
        k.vx *= 1.0 - std::min(0.25, 0.03 * vn);
        if (vn > 3.0)
        {
            e.wallHits += 1;
            if (std::getenv("WALLDBG"))
                std::printf("WALL kart %d s=%.0f lat=%.1f v=%.1f vn=%.1f drift=%d pow=%.2f\n", e.pid, k.s, k.lat, k.vx, vn, k.drifting ? 1 : 0, k.driftPower);
            k.drifting = false;
        }
    }
    k.scraping = true;
}

void Race::collide()
{
    for (size_t i = 0; i < karts.size(); ++i)
        for (size_t j = i + 1; j < karts.size(); ++j)
        {
            Kart& a = karts[i].kart;
            Kart& b = karts[j].kart;
            if (std::abs(a.z - b.z) > 1.2)
                continue;
            const double dx = b.x - a.x, dy = b.y - a.y, d = std::hypot(dx, dy);
            const double minD = 2.0 * Kart::kRadius;
            if (d >= minD || d < 1e-6)
                continue;
            const double nx = dx / d, ny = dy / d;
            const double push = 0.5 * (minD - d);
            a.x -= nx * push; a.y -= ny * push;
            b.x += nx * push; b.y += ny * push;
            double avx, avy, bvx, bvy;
            a.velocity(avx, avy);
            b.velocity(bvx, bvy);
            const double rel = (bvx - avx) * nx + (bvy - avy) * ny;
            if (rel < 0.0)
            {
                const double jn = -(1.0 + 0.4) * rel * 0.5;   // equal masses
                a.applyWorldDv(-jn * nx, -jn * ny);
                b.applyWorldDv(jn * nx, jn * ny);
            }
        }
}

void Race::laps(int i, double sBefore)
{
    Entry& e = karts[i];
    Kart& k = e.kart;
    e.dist += track.diff(k.s, sBefore);
    const int lapNow = static_cast<int>(std::floor(e.dist / track.length()));
    if (lapNow > e.lap && !e.finished)
    {
        const double lt = time - e.lapStart;
        e.lap = lapNow;
        e.lapStart = time;
        e.lapTimes.push_back(lt);
        const bool best = lt < e.bestLap;
        e.bestLap = std::min(e.bestLap, lt);
        if (!e.ai)
        {
            if (lt < ghostLap && m_rec.size() > 10)
            {
                ghost = m_rec;
                ghostLap = lt;
            }
            m_rec.clear();
            m_recClock = 0.0;
            char b[160];
            if (e.lap >= kLaps)
                std::snprintf(b, sizeof b, u8"골인! 랩 %s%s", fmtTime(lt).c_str(), best ? u8" (최고 기록)" : "");
            else
                std::snprintf(b, sizeof b, u8"랩 %d / %d — %s%s", e.lap + 1, kLaps, fmtTime(lt).c_str(),
                              best && e.lap > 1 ? u8"  최고 기록!" : "");
            post(b);
        }
        if (e.lap >= kLaps)
        {
            e.finished = true;
            e.finishTime = time;
            e.place = ++m_finishedCount;
        }
    }
}

// ---------------------------------------------------------------- one step
void Race::step(double dt, const Kart::Input& playerIn)
{
    if (state == State::Countdown)
    {
        time += dt;
        for (size_t i = 0; i < karts.size(); ++i)
        {
            Entry& e = karts[i];
            vertical(e, dt);
            // start boost: the accelerator pressed in the last 0.35 s before GO and held
            bool held;
            if (i == 0 && !playerAuto)
                held = playerIn.throttle > 0.0;
            else
                held = time > -0.30 + 0.25 * (1.0 - e.skill) * 4.0 && e.skill >= 0.93;   // the better AIs time it
            if (held && !e.startHeld)
                e.startPress = time;
            e.startHeld = held;
            e.kart.prevThrottle = held;
        }
        if (time >= 0.0)
        {
            state = State::Racing;
            time = 0.0;
            for (auto& e : karts)
            {
                e.lapStart = 0.0;
                if (e.startHeld && e.startPress >= -0.35)
                {
                    e.kart.boostTime = 1.6;
                    e.kart.boostKind = 2;
                    e.startBoost = true;
                }
            }
            post(u8"출발!");
        }
        return;
    }

    for (size_t i = 0; i < karts.size(); ++i)
    {
        Entry& e = karts[i];
        Kart& k = e.kart;
        Kart::Input in = (i == 0 && !playerAuto) ? playerIn : aiInput(static_cast<int>(i));
        if (e.finished)
        {
            // cool-down lap: keep going slowly
            in = aiInput(static_cast<int>(i));
            in.throttle = k.vx < 20.0 ? 0.5 : 0.0;
            in.boost = false;
            in.drift = false;
        }
        if (e.ai || playerAuto)
        {
            if (e.recoverTime > 0.0)
                e.recoverTime -= dt;
            else if (k.speed() < 1.5)
            {
                e.stuckTime += dt;
                if (e.stuckTime > 0.8)
                {
                    e.recoverTime = 1.1;
                    e.stuckTime = 0.0;
                }
            }
            else
                e.stuckTime = 0.0;
        }
        const bool boostEdge = in.boost && !e.prevBoostKey;
        e.prevBoostKey = in.boost;
        in.boost = boostEdge;
        const int boostsBefore = k.boosts;
        const int instantBefore = k.instantBoosts;
        const double gaugeBefore = k.gauge;
        const bool pad = !k.airborne && track.onPad(k.s, k.lat);
        const double sBefore = k.s;
        double x, y, h;
        track.pose(k.s, x, y, h);
        const double gp = std::atan(track.grade(k.s) * std::cos(wrapAngle(k.heading - h)));
        k.step(dt, in, track.surfaceZ(k.s), gp, pad);
        track.projectNear(k.x, k.y, k.s, 14.0, k.s, k.lat);
        barriers(e);
        vertical(e, dt);
        if (k.boosts < boostsBefore)
        {
            ++e.boostsUsed;
            if (!e.ai)
                post(u8"부스터!");
        }
        else if (!e.ai && k.boosts > boostsBefore && gaugeBefore > 0.5)
            post(u8"부스터 충전!");
        if (!e.ai && k.instantBoosts > instantBefore)
            post(u8"순간 부스터!");
        laps(static_cast<int>(i), sBefore);
    }
    collide();
    for (auto& e : karts)
        track.projectNear(e.kart.x, e.kart.y, e.kart.s, 4.0, e.kart.s, e.kart.lat);

    // ghost recording of the player's current lap (20 Hz)
    {
        const Kart& p = karts[0].kart;
        m_recClock += dt;
        if (m_recClock >= 0.05 || m_rec.empty())
        {
            m_recClock = 0.0;
            m_rec.push_back({ static_cast<float>(time - karts[0].lapStart), static_cast<float>(p.x),
                              static_cast<float>(p.y), static_cast<float>(p.z), static_cast<float>(p.heading),
                              static_cast<float>(p.pitch) });
        }
    }

    time += dt;
    bool all = true;
    for (const auto& e : karts)
        all = all && e.finished;
    if (state == State::Racing && (all || (karts[0].finished && time > karts[0].finishTime + 45.0)))
    {
        state = State::Finished;
        // karts that did not finish: placed by distance
        for (size_t i = 0; i < karts.size(); ++i)
            if (!karts[i].finished)
                karts[i].place = placeOf(static_cast<int>(i));
    }
}
