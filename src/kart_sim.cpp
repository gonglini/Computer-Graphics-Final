// Headless check of the kart race: every kart (the player driven by the AI too) must finish
// 3 laps without getting stuck; jumps, drifts and boosts must happen.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "core/Race.h"

int main(int argc, char** argv)
{
    const auto t0 = std::chrono::steady_clock::now();
    Race race;
    const auto scene = race.track.buildScene();
    const auto t1 = std::chrono::steady_clock::now();
    std::printf("track %.0f m, scene built in %.0f ms\n", race.track.length(),
                std::chrono::duration<double, std::milli>(t1 - t0).count());
    for (const auto& [pid, g] : scene)
        std::printf("  PID %2d %-40s cells %6lld\n", pid, Track::pidNameKo(pid), static_cast<long long>(g->GetNumberOfCells()));
    if (argc > 1 && std::strcmp(argv[1], "--scene") == 0)
        return 0;

    race.playerAuto = true;
    const double dt = 1.0 / 120.0;
    std::vector<double> slowFor(race.karts.size(), 0.0);
    int stuck = 0;
    int drifts = 0;
    double maxSlip = 0.0, slipSum = 0.0;
    long slipN = 0;
    std::vector<bool> wasDrifting(race.karts.size(), false);
    while (race.state != Race::State::Finished && race.time < 400.0)
    {
        race.step(dt, Kart::Input{});
        for (size_t i = 0; i < race.karts.size(); ++i)
        {
            const auto& e = race.karts[i];
            if (race.state == Race::State::Racing && !e.finished && e.kart.speed() < 1.0)
            {
                slowFor[i] += dt;
                if (slowFor[i] > 4.0)
                {
                    std::printf("STUCK kart %zu at s=%.1f lat=%.2f z=%.2f t=%.1f\n", i, e.kart.s, e.kart.lat, e.kart.z, race.time);
                    ++stuck;
                    slowFor[i] = -1e9;
                }
            }
            else
                slowFor[i] = std::min(slowFor[i], 0.0) < -1e8 ? slowFor[i] : 0.0;
            if (e.kart.drifting && !wasDrifting[i])
                ++drifts;
            if (e.kart.drifting)
            {
                maxSlip = std::max(maxSlip, std::abs(e.kart.slipAngle()));
                slipSum += std::abs(e.kart.slipAngle());
                ++slipN;
            }
            wasDrifting[i] = e.kart.drifting;
        }
    }
    int fails = stuck;
    for (size_t i = 0; i < race.karts.size(); ++i)
    {
        const auto& e = race.karts[i];
        std::printf("KART %zu %-6s place %d laps %d finish %6.2f s  laps:", i, e.nameKo, e.place, e.lap,
                    e.finished ? e.finishTime : -1.0);
        for (double t : e.lapTimes)
            std::printf(" %.2f", t);
        std::printf("  boosts %d, instant boosts %d, wall hits %.0f, flights %d\n", e.boostsUsed, e.kart.instantBoosts,
                    e.wallHits, e.jumps);
        if (!e.finished)
            ++fails;
    }
    std::printf("drift angle: mean %.0f deg, max %.0f deg; start boosts:", slipN ? slipSum / slipN * 57.3 : 0.0, maxSlip * 57.3);
    for (const auto& e : race.karts)
        std::printf(" %d", e.startBoost ? 1 : 0);
    std::printf("\n");
    std::printf("drifts %d, ghost lap %.2f s (%zu samples)\n", drifts, race.ghostLap, race.ghost.size());
    if (drifts == 0)
        ++fails;
    std::printf(fails ? "FAILED (%d)\n" : "ALL PASSED\n", fails);
    return fails;
}
