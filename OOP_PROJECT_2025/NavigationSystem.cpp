#include "NavigationSystem.h"

Direction decideDiretion(const Position &carPos, const Position &target)
{
    const int dx = target.x - carPos.x;
    const int dy = target.y - carPos.y;

    if (dx == 0 && dy == 0) return Direction::UNKNOWN;

    // Important: avoid always prioritizing Y.
    // If dy is small (e.g., 1) but speed is 2 and dx is large, prioritizing Y can cause
    // endless oscillation (y toggles 19<->21, never reaching 20). Choose the dominant axis.
    if (abs(dx) >= abs(dy)) {
        if (dx > 0) return Direction::RIGHT;
        if (dx < 0) return Direction::LEFT;
    }

    if (dy > 0) return Direction::UP;
    if (dy < 0) return Direction::DOWN;
    return Direction::UNKNOWN;
}

bool isAheadInDirection(const Position &carPos, const Direction &carDir, const Position &objPos)
{
    switch (carDir) {
        case Direction::UP: return objPos.x == carPos.x && objPos.y > carPos.y;
        case Direction::DOWN: return objPos.x == carPos.x && objPos.y < carPos.y;
        case Direction::LEFT: return objPos.y == carPos.y && objPos.x < carPos.x;
        case Direction::RIGHT: return objPos.y == carPos.y && objPos.x > carPos.x;
        case Direction::UNKNOWN: return false;
    }
    return false;
}

NavigationSystem::NavigationSystem(string id, SensorFusionEngine *engine): id(id), trgt_idx(0), engine(engine) 
{
    clog << "[+NAV<" << id << ">]  Hello , I'll be your GPS today" << endl;
}

NavigationSystem::~NavigationSystem()
{
    clog << "[-NAV<" << id << ">] You've arrived! Shutting down..." << endl;
}

void NavigationSystem::setTargets(const vector<Position> &targets)
{
    this->targets = targets;
    trgt_idx = 0;
}

Position NavigationSystem::getCurrentTarget() const
{
    if (trgt_idx < targets.size()) {
        return targets[trgt_idx];
    }
    return {-1, -1};    //Invalid position if no targets
}

bool NavigationSystem::reachedTarget()
{
    return trgt_idx >= targets.size();
}

void NavigationSystem::advanceIfReached(const Position &carPos)
{
    if (trgt_idx < targets.size()) {
        const Position &target = targets[trgt_idx];
        if (carPos.x == target.x && carPos.y == target.y) {
            trgt_idx++;
        }
    }
}

void NavigationSystem::syncNavigationSystem(const vector<SensorReading> &sensorData)
{
    if (!engine) return;
    fused_readings = engine->fuseSensorData(sensorData);
}

NavigationDecision NavigationSystem::makeDecision(const Position &carPos, const Direction &carDir, SpeedState currentSpeed)
{
    NavigationDecision decision;
    decision.newDirection = carDir;
    SpeedState targetSpeed = SpeedState::FULL_SPEED;    //determine target speed based on obstacles and navigation

    //if no targets left, stop 
    if (reachedTarget()) {
        targetSpeed = SpeedState::STOPPED;
    }
    
    for (auto &fr : fused_readings) {

        //traffic light
        if (!fr.LightColour.empty()
            && isAheadInDirection(carPos, carDir, fr.pos)
            && (abs(fr.pos.x - carPos.x) + abs(fr.pos.y - carPos.y) <= 3)) {
            if (fr.LightColour == "RED") {
                targetSpeed = SpeedState::STOPPED;
                break;
            }
            if (fr.LightColour == "YELLOW") {
                if (targetSpeed == SpeedState::FULL_SPEED) {
                    targetSpeed = SpeedState::HALF_SPEED;
                }
            }
        }

        //moving object: if ahead within 2, slow down but do NOT stop
        if (fr.speed > 0 && isAheadInDirection(carPos, carDir, fr.pos)) {
            int md = abs(fr.pos.x - carPos.x) + abs(fr.pos.y - carPos.y);
            if (md <= 2) {
                if (targetSpeed == SpeedState::FULL_SPEED) {    //decelerate to half speed
                    targetSpeed = SpeedState::HALF_SPEED;       //if already on half keep going
                }
            }
        }

        //stop sign -> slow down
        if (fr.SignText == "Stop" && isAheadInDirection(carPos, carDir, fr.pos)
            && (abs(fr.pos.x - carPos.x) + abs(fr.pos.y - carPos.y) <= 2)) {
            if (targetSpeed == SpeedState::FULL_SPEED) {
                targetSpeed = SpeedState::HALF_SPEED;
            }
        }
    }

    //navigation
    if (trgt_idx < targets.size()) {    
        Position target = targets[trgt_idx];

        int distance = abs(carPos.x - target.x) + abs(carPos.y - target.y); //manhattan distance
        if (distance == 0) {
            targetSpeed = SpeedState::STOPPED;      //when reaching the target stop
        }
        
        if (distance <= 5 && targetSpeed != SpeedState::STOPPED) {
            //approaching goal slow down to half speed
            if (targetSpeed == SpeedState::FULL_SPEED) {
                targetSpeed = SpeedState::HALF_SPEED;
            }
        }

        decision.newDirection = decideDiretion(carPos, target);
    }

    //Stepwise adjust from currentSpeed toward targetSpeed (no instant jumps)
    int cur = static_cast<int>(currentSpeed);
    int trgt = static_cast<int>(targetSpeed);
    SpeedState next = currentSpeed;

    if (cur < trgt) {
        next = (currentSpeed == SpeedState::STOPPED) ? SpeedState::HALF_SPEED : SpeedState::FULL_SPEED;
    }
    else if (cur > trgt) {
        next = (currentSpeed == SpeedState::FULL_SPEED) ? SpeedState::HALF_SPEED : SpeedState::STOPPED;
    }

    decision.speed = next;

    return decision;
}