#include "SelfDrivingCar.h"

#include "GridWorld.h"
#include "Sensors.h"

SelfDrivingCar::SelfDrivingCar(string id, Position pos, Direction dir, NavigationSystem &nav, const GridWorld *world)
:MovingObject(id, '@', pos, dir, 0), state(SpeedState::STOPPED), nav(nav), world(world)
{
    clog << "[+SDC<" << id << ">] Self-driving car initialized at (" << pos.x << "," << pos.y << ")";
    clog << " facing <" << directionToString(dir) << "> - No driver's license required!" << endl;
}

SelfDrivingCar::~SelfDrivingCar()
{
    clog << "[-SDC<" << id << ">] Our journey is complete. Goodbye!" << endl;
}

void SelfDrivingCar::accelerate()
{
    if (state == SpeedState::STOPPED) {
        state = SpeedState::HALF_SPEED;
    }
    else if (state == SpeedState::HALF_SPEED) {
        state = SpeedState::FULL_SPEED;
    }
}

void SelfDrivingCar::decelerate()
{
    if (state == SpeedState::FULL_SPEED) {
        state = SpeedState::HALF_SPEED;
    }
    else if (state == SpeedState::HALF_SPEED) {
        state = SpeedState::STOPPED;
    }
}

void SelfDrivingCar::applySpeed()
{
    switch (state) {
        case SpeedState::STOPPED: speed = 0; break;
        case SpeedState::HALF_SPEED: speed = 1; break;
        case SpeedState::FULL_SPEED: speed = 2; break;
    }
}

void SelfDrivingCar::setSensorData(const vector<SensorReading> &sensorData)
{
    pendingSensorData = sensorData;
}

void SelfDrivingCar::update()
{
    //If we have pending sensor data, use it this is for manual test cases
    if (!pendingSensorData.empty()) {
        vector<SensorReading> data = std::move(pendingSensorData);
        pendingSensorData.clear();
        update(data);
        return;
    }

    if (world) {
        vector<SensorReading> all;

        auto radarReadings = radar.sense(*world, *this);
        auto cameraReadings = camera.sense(*world, *this);
        auto lidarReadings = lidar.sense(*world, *this);

        all.reserve(radarReadings.size() + cameraReadings.size() + lidarReadings.size());
        all.insert(all.end(), radarReadings.begin(), radarReadings.end());
        all.insert(all.end(), cameraReadings.begin(), cameraReadings.end());
        all.insert(all.end(), lidarReadings.begin(), lidarReadings.end());

        update(all);        //call the other update function (with sensor data)
        return;
    }

    //no data 
    update(vector<SensorReading>{});
}

void SelfDrivingCar::update(const vector<SensorReading> &sensorData)
{
    nav.syncNavigationSystem(sensorData);

    const Position carPos = getPosition();
    const Position curTarget = nav.getCurrentTarget();

    //stop if you are already at the target
    if (curTarget.x != -1 && curTarget.y != -1
        && carPos.x == curTarget.x && carPos.y == curTarget.y) {
        nav.advanceIfReached(carPos);
        state = SpeedState::STOPPED;
        applySpeed();
        return;
    }

    if (nav.reachedTarget()) {
        state = SpeedState::STOPPED;
        applySpeed();
        return;
    }

    const Direction carDir = getDirection();
    NavigationDecision decision = nav.makeDecision(carPos, carDir, state);

    dir = decision.newDirection;
    state = decision.speed;

    applySpeed();
    
    MovingObject::update();

    //if we just reached the target after moving advance and stop
    nav.advanceIfReached(getPosition());
    if (nav.reachedTarget()) {
        state = SpeedState::STOPPED;
        applySpeed();
    }
}