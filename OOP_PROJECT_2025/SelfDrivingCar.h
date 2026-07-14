#pragma once

#include "WorldObject.h"
#include "Utils.h"
#include "NavigationSystem.h"
#include "Sensors.h"
#include <cstddef>
#include <vector>
using namespace std;

class GridWorld;

class SelfDrivingCar : public MovingObject {
    private: 
        SpeedState state;
        NavigationSystem &nav;
        vector<SensorReading> pendingSensorData;
        const GridWorld *world = nullptr;
        RadarSensor radar;
        CameraSensor camera;
        LidarSensor lidar;

    public:
        SelfDrivingCar(string id, Position pos, Direction dir, NavigationSystem &nav, const GridWorld *world = nullptr);
        ~SelfDrivingCar();
        void setSensorData(const vector<SensorReading> &sensorData);

        void update() override;
        void update(const vector<SensorReading> &sensorData);
        void accelerate();
        void decelerate();
        void applySpeed();
        SpeedState getSpeedState() const { return state; }
};