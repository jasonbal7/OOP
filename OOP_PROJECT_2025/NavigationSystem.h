#pragma once 

#include <cstddef>
#include <vector>
#include <string>
#include "Sensors.h"
#include "WorldObject.h"
#include "Utils.h"
#include "SensorFusionEngine.h"
using namespace std;

class NavigationSystem {
    private:
        string id;
        vector<Position> targets;
        size_t trgt_idx;
        vector<SensorReading> fused_readings;
        SensorFusionEngine *engine;
    
    public:
        NavigationSystem(string id,SensorFusionEngine *engine);
        ~NavigationSystem();
        void setTargets(const vector<Position> &targets);
        void syncNavigationSystem(const vector<SensorReading> &sensorData);
        NavigationDecision makeDecision(const Position &carPos, const Direction &carDir, SpeedState currentSpeed);
        void advanceIfReached(const Position &carPos);
        Position getCurrentTarget() const;
        bool reachedTarget();
};
