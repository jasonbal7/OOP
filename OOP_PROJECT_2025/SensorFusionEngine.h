#pragma once

#include <vector>
#include "Sensors.h"
#include <unordered_map>
using namespace std;


class SensorFusionEngine {
    private:
        double confidenceThreshold;
    
    public:
        SensorFusionEngine(double threshold = 0.3);
        vector<SensorReading> fuseSensorData(const vector<SensorReading> &sensorData);  
};

inline SensorFusionEngine::SensorFusionEngine(double threshold):confidenceThreshold(threshold) {}

inline vector<SensorReading> SensorFusionEngine::fuseSensorData(const vector<SensorReading> &sensorData)
{
    unordered_map<string, vector<SensorReading>> grouped;

    for (const auto &data: sensorData) {            //group by object id
        grouped[data.objectId].push_back(data);
    }

    vector<SensorReading> result;
    //merge data for each group
    for (auto &[objectId, readings] : grouped) {

        SensorReading fused{};
        fused.objectId = objectId;
        fused.type = readings.front().type;
        fused.dir = Direction::UNKNOWN;

        double totalWeight = 0.0;
        double distSum = 0.0;
        double confWeightedSum = 0.0;
        //Speed uses only contributing sensors (speed > 0)
        double speedWeight = 0.0;
        double speedSum = 0.0;

        bool bicycleDetected = false;

        for (const auto & r : readings) {
            double w = r.confidence;
            totalWeight += w;

            distSum += r.distance * w;
            if (r.speed > 0) {
                speedSum += r.speed * w;
                speedWeight += w;
            }
            confWeightedSum += r.confidence * w;

            if (r.objectId.find("Bike") != string::npos) {
                bicycleDetected = true;
            }
            
            if (!r.SignText.empty()) {
                fused.SignText = r.SignText;
            }

            if (!r.LightColour.empty()) {
                fused.LightColour = r.LightColour;
            }

            if (r.dir != Direction::UNKNOWN) {
                fused.dir = r.dir;
            }

            fused.pos = r.pos;
        }

        fused.distance = (totalWeight > 0) ? int(distSum / totalWeight) : -1;
        fused.speed = (speedWeight > 0) ? int((speedSum / speedWeight) + 0.5) : 0;
        fused.confidence = (totalWeight > 0) ? confWeightedSum / totalWeight : 0;

        if (fused.confidence < confidenceThreshold && !bicycleDetected) 
            continue;
        
        result.push_back(fused);
    }
    return result;
}