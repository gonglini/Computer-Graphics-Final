#pragma once

// Material palette. Every mesh stores a palette index per cell in "ElementScalar";
// the application maps it through one indexed lookup table.
namespace Palette
{
enum Index
{
    Body = 0,     // truck cab paint
    Glass,
    Headlight,
    Cargo,        // cargo box paint
    Tire,
    Rim,
    Trim,         // bumpers, chassis, dark plastic
    Asphalt,
    LaneWhite,
    Pole,
    Barrel,
    Crate,
    WallRed,
    Concrete,
    Window,
    Brick,
    Trunk,
    Leaf,
    LeafDark,
    LampPost,
    Lamp,
    NpcBlue,
    NpcWhite,
    Taillight,
    Grass,
    NpcGreen,
    Sidewalk,
    SignalOff,    // unlit signal lamp
    SignalGreen,
    SignRed,
    LaneYellow,   // center (median) line
    Water,
    Roof,         // red tiles
    RoofGray,
    Stucco,       // house walls
    Metal,        // guard rails, gantry
    SignGreen,    // highway sign boards
    LeafLight,
    Jersey,       // concrete median barrier
    EgoSilver,    // player car paints (vehicle selection)
    EgoBlack,
    TunnelTile,   // tunnel walls (light ceramic tiles)
    // ---- kart racer
    KartRed,
    KartBlue,
    KartGreen,
    KartYellow,
    Suit,         // driver suit
    Helmet,
    KerbRed,
    BoostPad,     // glowing cyan pads
    Checker,      // black squares of the start line
    Dirt,
    Count
};

inline const double* color(int i)
{
    static const double kColors[Count][3] = {
        { 0.78, 0.10, 0.08 },  // Body
        { 0.10, 0.15, 0.22 },  // Glass
        { 1.00, 0.95, 0.78 },  // Headlight
        { 0.93, 0.76, 0.16 },  // Cargo
        { 0.07, 0.07, 0.08 },  // Tire
        { 0.72, 0.73, 0.76 },  // Rim
        { 0.20, 0.20, 0.22 },  // Trim
        { 0.27, 0.28, 0.33 },  // Asphalt
        { 0.97, 0.97, 0.97 },  // LaneWhite
        { 0.95, 0.48, 0.10 },  // Pole
        { 0.92, 0.30, 0.06 },  // Barrel
        { 0.58, 0.40, 0.20 },  // Crate
        { 0.82, 0.10, 0.10 },  // WallRed
        { 0.80, 0.80, 0.83 },  // Concrete
        { 0.40, 0.68, 0.95 },  // Window
        { 0.88, 0.56, 0.40 },  // Brick
        { 0.52, 0.33, 0.18 },  // Trunk
        { 0.26, 0.68, 0.24 },  // Leaf
        { 0.16, 0.50, 0.20 },  // LeafDark
        { 0.42, 0.42, 0.45 },  // LampPost
        { 1.00, 0.92, 0.62 },  // Lamp
        { 0.13, 0.32, 0.78 },  // NpcBlue
        { 0.90, 0.90, 0.92 },  // NpcWhite
        { 0.85, 0.04, 0.04 },  // Taillight
        { 0.40, 0.72, 0.28 },  // Grass
        { 0.14, 0.58, 0.36 },  // NpcGreen
        { 0.58, 0.57, 0.55 },  // Sidewalk
        { 0.18, 0.12, 0.10 },  // SignalOff
        { 0.25, 1.00, 0.45 },  // SignalGreen
        { 0.85, 0.08, 0.08 },  // SignRed
        { 0.96, 0.74, 0.10 },  // LaneYellow
        { 0.10, 0.22, 0.30 },  // Water
        { 0.90, 0.34, 0.22 },  // Roof
        { 0.28, 0.48, 0.82 },  // RoofGray
        { 0.99, 0.94, 0.82 },  // Stucco
        { 0.85, 0.87, 0.90 },  // Metal
        { 0.05, 0.42, 0.22 },  // SignGreen
        { 0.50, 0.80, 0.30 },  // LeafLight
        { 0.58, 0.57, 0.55 },  // Jersey
        { 0.62, 0.64, 0.68 },  // EgoSilver
        { 0.07, 0.08, 0.09 },  // EgoBlack
        { 0.80, 0.79, 0.74 },  // TunnelTile
        { 0.86, 0.12, 0.10 },  // KartRed
        { 0.12, 0.38, 0.90 },  // KartBlue
        { 0.12, 0.70, 0.30 },  // KartGreen
        { 0.98, 0.78, 0.10 },  // KartYellow
        { 0.15, 0.16, 0.20 },  // Suit
        { 0.96, 0.96, 0.98 },  // Helmet
        { 0.95, 0.16, 0.16 },  // KerbRed
        { 0.10, 0.95, 1.00 },  // BoostPad
        { 0.05, 0.05, 0.06 },  // Checker
        { 0.55, 0.43, 0.30 },  // Dirt
    };
    return kColors[i];
}
}
