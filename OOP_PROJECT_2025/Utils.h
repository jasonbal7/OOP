#pragma once

#include <iomanip>
#include <sstream>
#include <string>
#include <random>

#include "WorldObject.h"

enum class SpeedState { STOPPED, HALF_SPEED, FULL_SPEED };
enum class LightColour { RED, YELLOW, GREEN };

struct NavigationDecision {
    Direction newDirection;
    SpeedState speed;
};

//Header-only utilities: must be inline to avoid redefinition at link time
inline string directionToString(Direction dir)
{
    switch (dir) {
        case Direction::UP: return "UP";
        case Direction::DOWN: return "DOWN";
        case Direction::LEFT: return "LEFT";
        case Direction::RIGHT: return "RIGHT";
        default: return "UNKNOWN";
    }
}

inline string speedStateToString(SpeedState s)
{
    switch (s) {
        case SpeedState::STOPPED: return "STOPPED";
        case SpeedState::HALF_SPEED: return "HALF_SPEED";
        case SpeedState::FULL_SPEED: return "FULL_SPEED";
        default: return "UNKNOWN";
    }
}

inline string formatDouble(double value, int precision = 2)
{
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision) << value;
    return oss.str();
}

inline string ColourtoString(LightColour colour)
{
    switch (colour) {
        case LightColour::RED: return "RED";
        case LightColour::YELLOW: return "YELLOW";
        case LightColour::GREEN: return "GREEN";
        default: return "UNKNOWN";
    }
}


inline Direction randomDirection(std::mt19937& rng)
{
    return static_cast<Direction>(rng() % 4);
}

inline Position randomPosition(std::mt19937& rng, int maxX, int maxY)
{
    uniform_int_distribution<int> xDist(0, maxX - 1);
    uniform_int_distribution<int> yDist(0, maxY - 1);
    return { xDist(rng), yDist(rng) };
}