#include "Sensors.h"

#include "GridWorld.h"
#include "SelfDrivingCar.h"
#include "StaticObjects.h"

#include <cstdlib>

vector<SensorReading> LidarSensor::sense(const GridWorld &world, const SelfDrivingCar &car)
{
    vector<SensorReading> readings;
    Position carPos = car.getPosition();

    for (int dx = -range; dx <= range; ++dx) {
        for (int dy = -range; dy <= range; ++dy) {
            Position p{carPos.x + dx, carPos.y + dy};

            if (!world.isInBounds(p)) continue;

            int distance = abs(dx) + abs(dy);
            if (distance > range) continue;

            auto objects = world.getCell(p);
            for (auto *obj : objects) {
                if (obj->getId() == car.getId()) continue;

                double confidence = accuracy * (1.0 - double(distance) / range);
                if (confidence < 0.0) confidence = 0.0;
                if (confidence > 1.0) confidence = 1.0;

                SensorReading r;
                r.objectId = obj->getId();
                r.pos = p;
                r.distance = distance;
                r.confidence = confidence;
                r.speed = 0;
                r.dir = Direction::UNKNOWN;
                r.SignText = "";
                r.LightColour = "";

                if (dynamic_cast<MovingObject *>(obj)) r.type = "MOVING_OBJECT";
                else r.type = "STATIC_OBJECT";

                readings.push_back(r);
            }
        }
    }
    return readings;
}

vector<SensorReading> RadarSensor::sense(const GridWorld &world, const SelfDrivingCar &car)
{
    vector<SensorReading> readings;
    Position carPos = car.getPosition();
    Direction dir = car.getDirection();

    for (int d = 1; d <= range; ++d) {
        Position p = carPos;

        switch (dir) {
            case Direction::UP: p.y += d; break;
            case Direction::DOWN: p.y -= d; break;
            case Direction::LEFT: p.x -= d; break;
            case Direction::RIGHT: p.x += d; break;
            case Direction::UNKNOWN: break;
        }

        if (!world.isInBounds(p)) continue;

        auto objects = world.getCell(p);
        for (auto *obj : objects) {
            auto *movingObj = dynamic_cast<MovingObject *>(obj);

            if (!movingObj || (obj->getId() == car.getId()))
                continue; // ignore non moving objects

            double confidence = accuracy * (1.0 - double(d) / range);
            if (confidence < 0.0) confidence = 0.0;
            if (confidence > 1.0) confidence = 1.0;

            SensorReading r;
            r.type = "MOVING_OBJECT";
            r.objectId = obj->getId();
            r.pos = p;
            r.distance = d;
            r.confidence = confidence;
            r.speed = movingObj->getSpeed();
            r.dir = movingObj->getDirection();
            r.SignText = "";
            r.LightColour = "";

            readings.push_back(r);
        }
    }
    return readings;
}

vector<SensorReading> CameraSensor::sense(const GridWorld &world, const SelfDrivingCar &car)
{
    vector<SensorReading> readings;
    Position carPos = car.getPosition();
    Direction dir = car.getDirection();

    for (int dx = -range; dx <= range; ++dx) {
        for (int dy = -range; dy <= range; ++dy) {
            Position p = carPos;

            switch (dir) {
                case Direction::UP:
                    p.x += dx;
                    p.y += dy;
                    if (dy < 0) continue;
                    break;
                case Direction::DOWN:
                    p.x += dx;
                    p.y -= dy;
                    if (dy < 0) continue;
                    break;
                case Direction::LEFT:
                    p.x -= dy;
                    p.y += dx;
                    if (dy < 0) continue;
                    break;
                case Direction::RIGHT:
                    p.x += dy;
                    p.y += dx;
                    if (dy < 0) continue;
                    break;
                case Direction::UNKNOWN:
                    break;
            }

            if (!world.isInBounds(p)) continue;

            int distance = abs(dx) + abs(dy);
            if (distance > range) continue;

            auto objects = world.getCell(p);
            for (auto *obj : objects) {
                if (obj->getId() == car.getId()) continue;

                double confidence = accuracy * (1.0 - double(distance) / range);
                if (confidence < 0.0) confidence = 0.0;
                if (confidence > 1.0) confidence = 1.0;

                SensorReading r;
                r.distance = distance;
                r.pos = p;
                r.objectId = obj->getId();
                r.confidence = confidence;
                r.speed = 0;
                r.dir = Direction::UNKNOWN;
                r.SignText = "";
                r.LightColour = "";

                if (auto *movingObj = dynamic_cast<MovingObject *>(obj)) {
                    r.speed = movingObj->getSpeed();
                    r.dir = movingObj->getDirection();
                    r.type = "MOVING_OBJECT";
                }

                if (auto *sign = dynamic_cast<TrafficSign *>(obj)) {
                    r.SignText = sign->getText();
                    r.type = "SIGN";
                } else if (auto *light = dynamic_cast<TrafficLight *>(obj)) {
                    r.type = "TRAFFIC_LIGHT";
                    LightColour lc = light->getColour();
                    switch (lc) {
                        case LightColour::RED: r.LightColour = "RED"; break;
                        case LightColour::YELLOW: r.LightColour = "YELLOW"; break;
                        case LightColour::GREEN: r.LightColour = "GREEN"; break;
                    }
                }

                readings.push_back(r);
            }
        }
    }
    return readings;
}
