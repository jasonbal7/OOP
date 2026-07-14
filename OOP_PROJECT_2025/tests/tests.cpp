#include "../StaticObjects.h"
#include "../SelfDrivingCar.h"
#include "../Sensors.h"
#include "../SensorFusionEngine.h"
#include "../Utils.h"
#include "../GridWorld.h"

#include <iostream>
#include <vector>
#include <fstream>
#include <sstream>
#include <stdexcept>

using namespace std;

struct TestFailure : std::runtime_error {
    using std::runtime_error::runtime_error;
};

#define EXPECT_TRUE(cond) \
    do { \
        if (!(cond)) { \
            std::ostringstream _oss; \
            _oss << "EXPECT_TRUE failed: " << #cond << " (" << __FILE__ << ":" << __LINE__ << ")"; \
            throw TestFailure(_oss.str()); \
        } \
    } while (0)

#define EXPECT_EQ(a, b) \
    do { \
        const auto _a = (a); \
        const auto _b = (b); \
        if (!(_a == _b)) { \
            std::ostringstream _oss; \
            _oss << "EXPECT_EQ failed: " << #a << " != " << #b << " (" << __FILE__ << ":" << __LINE__ << ")"; \
            throw TestFailure(_oss.str()); \
        } \
    } while (0)

void printReadings(const string &name, const vector<SensorReading> &readings)
{
    cout << "\n[" << name << "]\n";
    for (const auto &r : readings) {
        cout << "  id=" << r.objectId
             << " type=" << r.type
             << " pos=(" << r.pos.x << "," << r.pos.y << ")"
             << " dist=" << r.distance
             << " conf=" << formatDouble(r.confidence)
             << " speed=" << r.speed
             << " dir=" << directionToString(r.dir);
        if (!r.SignText.empty()) cout << " sign='" << r.SignText << "'";
        if (!r.LightColour.empty()) cout << " light=" << r.LightColour;
        cout << "\n";
    }
}

void StopAtRed_Test()
{
    GridWorld world("TestWorld:1", 5, 5);

    auto *light = new TrafficLight("TestLight:1", {3, 0}, LightColour::RED);
    
    RadarSensor radar;
    CameraSensor camera;
    LidarSensor lidar;

    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:1", &fusionEngine);

    nav.setTargets({{4, 0}});

    auto *self_driving_car = new SelfDrivingCar("TestSDC:1", {0, 0}, Direction::RIGHT, nav, &world);

    world.addObject(light);
    world.addObject(self_driving_car);

    int steps = 8;
    Position prevPos = self_driving_car->getPosition();

    cout << "Debug prints for StopAtRed_Test:\n";
    for (int tick = 0; tick <= steps; tick++) {

        cout << "Tick " << tick << "\n";
        world.update();

        //Debug: prints
        {   
            const Position p = self_driving_car->getPosition();
            const Position t = nav.getCurrentTarget();
            cout << "Light colour: " << ColourtoString(light->getColour()) << "\n";
            cout << "SDC pos: (" << p.x << "," << p.y << ")";
            cout << " target: (" << t.x << "," << t.y << ")\n";
            cout << "SDC speed state: " << speedStateToString(self_driving_car->getSpeedState()) << "\n";

            //Assertions:
            //Whenever the light is RED, the car must be STOPPED and must not move.
            if (light->getColour() == LightColour::RED) {
                EXPECT_EQ(self_driving_car->getSpeedState(), SpeedState::STOPPED);
                EXPECT_EQ(p.x, prevPos.x);
                EXPECT_EQ(p.y, prevPos.y);
            }
        }

        prevPos = self_driving_car->getPosition();
    }
}

vector<SensorReading> collectAllSensorData(GridWorld &world, SelfDrivingCar &sdc, RadarSensor &radar,
CameraSensor &camera, LidarSensor &lidar)
{
    auto radarReadings = radar.sense(world, sdc);
    auto cameraReadings = camera.sense(world, sdc);
    auto lidarReadings = lidar.sense(world, sdc);

    vector<SensorReading> all;
    all.reserve(radarReadings.size() + cameraReadings.size() + lidarReadings.size());
    all.insert(all.end(), radarReadings.begin(), radarReadings.end());
    all.insert(all.end(), cameraReadings.begin(), cameraReadings.end());
    all.insert(all.end(), lidarReadings.begin(), lidarReadings.end());
    return all;
}

void tickWithInjectedSensors(GridWorld &world,  SelfDrivingCar &sdc,RadarSensor &radar, CameraSensor &camera, LidarSensor &lidar)
{
    auto all = collectAllSensorData(world, sdc, radar, camera, lidar);
    sdc.setSensorData(all);
    world.update();
}

void tickWithInjectedData(GridWorld &world, SelfDrivingCar &sdc, const vector<SensorReading> &data)
{
    sdc.setSensorData(data);
    world.update();
}

void MovingObjectAhead_SlowDown_Test(Direction otherDir)
{
    GridWorld world("TestWorld2", 10, 10);
    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:2", &fusionEngine);
    nav.setTargets({{0, 9}});

    auto *sdc = new SelfDrivingCar("TestSDC:2", {0, 0}, Direction::UP, nav, &world);
    world.addObject(sdc);

    RadarSensor radar;
    CameraSensor camera;
    LidarSensor lidar;

    //warm-up: get to FULL_SPEED (STOP -> HALF -> FULL)
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);

    EXPECT_EQ(sdc->getSpeedState(), SpeedState::FULL_SPEED);

    //place a moving object 2 cells ahead in the same lane
    //its direction can be same/opposite/crossing; current navigation logic slows down regardless
    auto *other = new MovingObject("Car:1", 'C', {0, 5}, otherDir, 1);
    world.addObject(other);

    const Position before = sdc->getPosition();

    //next tick: should decelerate FULL -> HALF and move only 1 step
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::HALF_SPEED);

    const Position after = sdc->getPosition();
    EXPECT_EQ(after.x, before.x);
    EXPECT_EQ(after.y, before.y + 1);
}

void MovingObject_SlowDown_Test()
{
    MovingObjectAhead_SlowDown_Test(Direction::UP);         //same direction

    MovingObjectAhead_SlowDown_Test(Direction::DOWN);       //pposite direction (coming towards us)
    
    MovingObjectAhead_SlowDown_Test(Direction::RIGHT);      //crossing direction
}

void StopSign_SlowDown_Test()
{
    GridWorld world("TestWorld:StopSign", 20, 20);
    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:StopSign", &fusionEngine);
    nav.setTargets({{0, 19}}); // far enough so "approaching goal" doesn't force slowdown

    auto *sdc = new SelfDrivingCar("TestSDC:StopSign", {0, 0}, Direction::UP, nav, &world);
    world.addObject(sdc);

    RadarSensor radar;
    CameraSensor camera;
    LidarSensor lidar;

    //reach full speed
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::FULL_SPEED);

    //place the stop sign 2 cells ahead so it is within 2
    auto *stopSign = new TrafficSign("Sign:Stop", {0, 5}, "Stop");
    world.addObject(stopSign);

    const Position before = sdc->getPosition();
    tickWithInjectedSensors(world, *sdc, radar, camera, lidar);

    EXPECT_EQ(sdc->getSpeedState(), SpeedState::HALF_SPEED);
    const Position after = sdc->getPosition();
    EXPECT_EQ(after.x, before.x);
    EXPECT_EQ(after.y, before.y + 1);
}

void YellowThenRed_Test()
{
    GridWorld world("TestWorld:YellowRed", 25, 5);

    //startTick=9 => after updates: 10(G), 11(G), 12(Y), 13(Y), 0(R)
    auto *light = new TrafficLight("TestLight:YellowRed", {8, 0}, 9);

    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:YellowRed", &fusionEngine);
    nav.setTargets({{20, 0}}); 

    auto *sdc = new SelfDrivingCar("TestSDC:YellowRed", {0, 0}, Direction::RIGHT, nav, &world);

    world.addObject(light);
    world.addObject(sdc);

    world.update();     //Tick 1: STOP -> HALF, move +1
    world.update();     //Tick 2: HALF -> FULL, move +2 (now FULL at x=3)
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::FULL_SPEED);
    EXPECT_EQ(sdc->getPosition().x, 3);
    EXPECT_EQ(sdc->getPosition().y, 0);

    //Tick 3: light becomes YELLOW but it's still far; stay FULL and move +2 to x=5
    world.update();
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::FULL_SPEED);
    EXPECT_EQ(sdc->getPosition().x, 5);

    //Tick 4: light still YELLOW and now within 3; slow FULL->HALF and move only +1 to x=6
    world.update();
    EXPECT_EQ(light->getColour(), LightColour::YELLOW);
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::HALF_SPEED);
    EXPECT_EQ(sdc->getPosition().x, 6);

    //Tick 5: light turns RED; go HALF->STOP and do not move
    const Position before = sdc->getPosition();
    world.update();
    EXPECT_EQ(light->getColour(), LightColour::RED);
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::STOPPED);
    EXPECT_EQ(sdc->getPosition().x, before.x);
    EXPECT_EQ(sdc->getPosition().y, before.y);
}

void MultipleTargets_Test()
{
    GridWorld world("TestWorld:3", 10, 10);
    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:3", &fusionEngine);

    const vector<Position> targets = {{0, 1}, {0, 3}, {0, 5}, {0, 7}, {0, 9}};
    nav.setTargets(targets);

    auto *sdc = new SelfDrivingCar("TestSDC:3", {0, 0}, Direction::UP, nav, &world);
    world.addObject(sdc);

    size_t nextTargetIdx = 0;
    const int maxTicks = 20;

    for (int tick = 0; tick < maxTicks; ++tick) {
        world.update();

        const Position p = sdc->getPosition();
        while (nextTargetIdx < targets.size() &&
               p.x == targets[nextTargetIdx].x &&
               p.y == targets[nextTargetIdx].y) {
            ++nextTargetIdx;
        }

        const Position currentTarget = nav.getCurrentTarget();
        if (nextTargetIdx < targets.size()) {
            EXPECT_EQ(currentTarget.x, targets[nextTargetIdx].x);
            EXPECT_EQ(currentTarget.y, targets[nextTargetIdx].y);
        }
        else {
            EXPECT_EQ(currentTarget.x, -1);
            EXPECT_EQ(currentTarget.y, -1);
            EXPECT_EQ(p.x, targets.back().x);
            EXPECT_EQ(p.y, targets.back().y);
            EXPECT_EQ(sdc->getSpeedState(), SpeedState::STOPPED);
            return;
        }
    }
    throw TestFailure("MultipleTargets_Test: did not reach final target within maxTicks");
}

void LowConfidenceBike_NotIgnored_Test()
{
    GridWorld world("TestWorld:LowConfBike", 10, 10);
    SensorFusionEngine fusionEngine(0.3);
    NavigationSystem nav("Nav:LowConfBike", &fusionEngine);
    nav.setTargets({{0, 9}});

    auto *sdc = new SelfDrivingCar("TestSDC:LowConfBike", {0, 0}, Direction::UP, nav, &world);
    world.addObject(sdc);

    // reach full speed with empty readings
    tickWithInjectedData(world, *sdc, {});
    tickWithInjectedData(world, *sdc, {});
    EXPECT_EQ(sdc->getSpeedState(), SpeedState::FULL_SPEED);

    // Inject a low-confidence bike reading ahead (should still be considered)
    SensorReading bikeReading;
    bikeReading.objectId = "Bike:LowConf";
    bikeReading.type = "MOVING_OBJECT";
    bikeReading.pos = {0, 5};
    bikeReading.distance = 2;
    bikeReading.confidence = 0.1; // below threshold
    bikeReading.speed = 1;
    bikeReading.dir = Direction::UP;
    bikeReading.SignText = "";
    bikeReading.LightColour = "";

    const Position before = sdc->getPosition();
    tickWithInjectedData(world, *sdc, {bikeReading});

    EXPECT_EQ(sdc->getSpeedState(), SpeedState::HALF_SPEED);
    const Position after = sdc->getPosition();
    EXPECT_EQ(after.x, before.x);
    EXPECT_EQ(after.y, before.y + 1);
}


int main(void)
{
    //Redirect ctor/dtor logs (std::clog) away from the terminal.
    //IMPORTANT: restore the original rdbuf before exiting, otherwise iostream
    //shutdown may try to flush through a dangling streambuf and crash.
    std::streambuf *oldClogBuf = std::clog.rdbuf();
    std::ofstream logFile("tests/tests.log", ios::app);
    if (logFile.is_open()) {
        std::clog.rdbuf(logFile.rdbuf());
    }

    int exitCode = 0;
    try {
        StopAtRed_Test();
        cout << "\n[PASS] StopAtRed_Test\n";

        MovingObject_SlowDown_Test();
        cout << "[PASS] MovingObject_SlowDown_Test\n";

        StopSign_SlowDown_Test();
        cout << "[PASS] StopSign_SlowDown_Test\n";

        YellowThenRed_Test();
        cout << "[PASS] YellowThenRed_Test\n";

        MultipleTargets_Test();
        cout << "[PASS] MultipleTargets_Test\n";

        LowConfidenceBike_NotIgnored_Test();
        cout << "[PASS] LowConfidenceBike_NotIgnored_Test\n";
    }
    catch (const TestFailure &e) {
        cerr << "\n[FAIL] " << e.what() << "\n";
        exitCode = 1;
    }
    catch (const std::exception &e) {
        cerr << "\n[ERROR] " << e.what() << "\n";
        exitCode = 2;
    }

    std::clog.rdbuf(oldClogBuf);
    return exitCode;
}