#pragma once

#include "WorldObject.h"
#include <vector>
#include <string>

using namespace std;

class GridWorld;
class SelfDrivingCar;

struct SensorReading {
    string type;                //object type (CAR, BIKE, TRAFFIC_LIGHT, TRAFFIC_SIGN, PARKED, UNKNOWN)
    int distance;               //manhattan distance from the car
    Position pos;               //position of the detected object
    string objectId;            //id of the detected object
    double confidence;          //confidence level of the detection
    int speed;                  //speed of the detected object (if applicable)
    Direction dir;              //direction of the detected object (if applicable)
    string SignText;            //text of the detected traffic sign (if applicable)
    string LightColour;         //colour of the detected traffic light (if applicable)
};

class Sensor {
    protected:
        int range;
        double accuracy;  
    
    public:
        Sensor(int range, double accuracy) : range(range), accuracy(accuracy) {}
        virtual ~Sensor() {} 
        virtual vector<SensorReading> sense(const GridWorld &world, const SelfDrivingCar &car) = 0;
};

//LIDAR SENSOR
class LidarSensor: public Sensor {
    public:
        LidarSensor() : Sensor(9, 0.99) {}
        vector<SensorReading> sense(const GridWorld &world, const SelfDrivingCar &car) override;
};


//RADAR SENSOR
class RadarSensor: public Sensor {
    public:
        RadarSensor() : Sensor(12, 0.95) {}
        vector<SensorReading> sense(const GridWorld &world, const SelfDrivingCar &car) override;
};

//CAMERA SENSOR
class CameraSensor: public Sensor {
    public: 
        CameraSensor() : Sensor(7, 0.87) {}
        vector<SensorReading> sense(const GridWorld &world, const SelfDrivingCar &car) override;
};