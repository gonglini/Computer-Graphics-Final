#pragma once

#include <string>
#include <vector>

#include "Kart.h"
#include "Track.h"

// A 3-lap race: the player against AI karts, countdown, laps / sectors, positions,
// barriers, kart-to-kart bumps, jumps, drift boosts, best-lap ghost.
class Race
{
public:
    enum class State { Countdown, Racing, Finished };
    static constexpr int kLaps = 3;

    struct Entry
    {
        Kart kart;
        int pid = 1;
        int paint = 0;
        const char* nameKo = "";
        bool ai = true;
        double skill = 1.0;
        double lineOffset = 0.0;
        double dist = 0.0;           // unwrapped distance along the track since the start line
        int lap = 0;                 // completed laps
        double lapStart = 0.0;
        std::vector<double> lapTimes;
        double bestLap = 1e9;
        bool finished = false;
        double finishTime = 0.0;
        int place = 0;               // final place (0 = racing)
        bool prevBoostKey = false;
        int jumps = 0;
        double lastLanding = 0.0;
        int boostsUsed = 0;
        double maxAir = 0.0;
        double wallHits = 0;
        double stuckTime = 0.0;      // AI: pinned against a wall -> back out
        double recoverTime = 0.0;
        double startPress = -100.0;  // when the accelerator went down during the countdown
        bool startHeld = false;
        bool startBoost = false;
    };

    struct GhostSample { float t, x, y, z, h, p; };

    Track track;
    std::vector<Entry> karts;   // [0] = player
    State state = State::Countdown;
    double time = -3.0;          // race clock; < 0 = countdown
    bool playerAuto = false;     // the player kart is driven by the AI (demo / tests)

    // best lap of the player (this session) as a ghost
    std::vector<GhostSample> ghost;
    double ghostLap = 1e9;

    // short message for the HUD (UTF-8) and when it was posted
    std::string message;
    double messageTime = -100.0;

    Race();
    void reset(int aiCount = 3);
    void step(double dt, const Kart::Input& player);
    // places now (1 = leading)
    int placeOf(int i) const;
    bool ghostPose(double lapTime, double out[5]) const;   // x y z heading pitch

private:
    Kart::Input aiInput(int i) const;
    void vertical(Entry& e, double dt);
    void barriers(Entry& e);
    void collide();
    void laps(int i, double sBefore);
    void post(const std::string& m);
    std::vector<GhostSample> m_rec;
    double m_recClock = 0.0;
    int m_finishedCount = 0;
};
