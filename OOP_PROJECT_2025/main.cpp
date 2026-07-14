#include "GridWorld.h"
#include "WorldObject.h"
#include "StaticObjects.h"
#include "SelfDrivingCar.h"
#include "Sensors.h"
#include "SensorFusionEngine.h"
#include "Utils.h"
#include <iomanip>
#include <random>
#include <sstream>
#include <string>
#include <fstream>  
#include <iostream>

using namespace std;

void printHelp()
{
    cout << "Self-Driving Car Simulation\n";
    cout << "Usage: " << endl;
    cout << "--seed <n>                         Random seed (default: current time)" << endl;
    cout << "--dimX <n>                         World dimension X (default: 40)" << endl;
    cout << "--dimY <n>                         World dimension Y (default: 40)"  << endl;
    cout << "--numMovingCars <n>                Number of moving cars (default: 3)" << endl;
    cout << "--numMovingBikes <n>               Number of moving bikes (default: 4)" << endl;
    cout << "--numParkedCars <n>                Number of parked cars (default: 5)" << endl;
    cout << "--numStopSigns <n>                 Number of stop signs (default: 2)" << endl;
    cout << "--numTrafficLights <n>             Number of traffic lights (default: 2)" << endl;
    cout << "--simulationTicks <n>              Number of simulation ticks (default: 100)" << endl;
    cout << "--minConfidenceThreshold <value>   Minimum confidence threshold for sensor fusion (default: 0.3)" << endl;
    cout << "--gps <x1> <y1> [<x2> <y2> ...]    GPS target coordinates (required)" << endl << endl;
    cout << "--radius <n>                       Visualization radius around SDC (default: 5)" << endl;
    cout << "--help                             Show this help message" << endl;
    cout << "Example Usage:" << endl;
    cout << "./main --seed 12 --dimY 50 --gps 10 20 32 15" << endl;
}

struct options {
    int seed = time(nullptr);
    int dimX = 40;
    int dimY = 40;
    int numMovingCars = 13;
    int numMovingBikes = 7;
    int numParkedCars = 10;
    int numStopSigns = 5;
    int numTrafficLights = 10;
    int simulationTicks = 100;
    int radius = 5;
    double minConfidenceThreshold = 0.3;
    vector<Position> gpsTargets;
};

void handle_arguments(int argc, char *argv[], options &opts)
{
    for (int i = 1; i < argc; ++i) {
        string arg = argv[i];
        if (arg == "--seed" && i + 1 < argc) {
            opts.seed = stoi(argv[++i]);
        }
        else if (arg == "--dimX" && i + 1 < argc) {
            opts.dimX = stoi(argv[++i]);
        }
        else if (arg == "--dimY" && i + 1 < argc) {
            opts.dimY = stoi(argv[++i]);
        }
        else if (arg == "--numMovingCars" && i + 1 < argc) {
            opts.numMovingCars = stoi(argv[++i]);
        }
        else if (arg == "--numMovingBikes" && i + 1 < argc) {
            opts.numMovingBikes = stoi(argv[++i]);
        }
        else if (arg == "--numParkedCars" && i + 1 < argc) {
            opts.numParkedCars = stoi(argv[++i]);
        }
        else if (arg == "--numStopSigns" && i + 1 < argc) {
            opts.numStopSigns = stoi(argv[++i]);
        }
        else if (arg == "--numTrafficLights" && i + 1 < argc) {
            opts.numTrafficLights = stoi(argv[++i]);
        }
        else if (arg == "--simulationTicks" && i + 1 < argc) {
            opts.simulationTicks = stoi(argv[++i]);
        }
        else if (arg == "--minConfidenceThreshold" && i + 1 < argc) {
            opts.minConfidenceThreshold = stod(argv[++i]);
        }
        else if (arg == "--gps") {
            while (i + 2 < argc) {
                int x = stoi(argv[++i]);
                int y = stoi(argv[++i]);
                opts.gpsTargets.push_back({x, y});
                if (i + 1 >= argc || string(argv[i + 1]).rfind("--", 0) == 0) {
                    break;
                }
            }
        }
        else if (arg == "--radius" && i + 1 < argc) {
            opts.radius = stoi(argv[++i]);
        }
        else if (arg == "--help") {
            printHelp();
            exit(0);
        }
        else {
            cout << "Unknown argument: " << arg << "\n";
            printHelp();
            exit(1);
        }
    }
}

//randomly spawn objects
void populateWorld(GridWorld& world, std::mt19937& rng, const options& opts)
{
    //moving cars
    for (int i = 0; i < opts.numMovingCars; ++i) {
        auto* car = new MovingObject("Car:" + to_string(i), 'C', randomPosition(rng, opts.dimX, opts.dimY), randomDirection(rng), 1);
        world.addObject(car);
    }

    //moving bikes
    for (int i = 0; i < opts.numMovingBikes; ++i) {
        auto* bike = new MovingObject("Bike:" + to_string(i),'B',randomPosition(rng, opts.dimX, opts.dimY), randomDirection(rng), 2);
        world.addObject(bike);
    }

    //parked cars
    for (int i = 0; i < opts.numParkedCars; ++i) {
        auto* parked = new StationaryCar("Parked:" + to_string(i),randomPosition(rng, opts.dimX, opts.dimY));
        world.addObject(parked);
    }

    //stop signs
    for (int i = 0; i < opts.numStopSigns; ++i) {
        auto* sign = new TrafficSign("Sign:" + to_string(i),randomPosition(rng, opts.dimX, opts.dimY), "Stop");
        world.addObject(sign);
    }

    //traffic lights
    uniform_int_distribution<int> colourDist(0, 2);
    for (int i = 0; i < opts.numTrafficLights; ++i) {
        LightColour c = static_cast<LightColour>(colourDist(rng));
        auto* light = new TrafficLight(
            "Light:" + to_string(i),
            randomPosition(rng, opts.dimX, opts.dimY),
            c
        );
        world.addObject(light);
    }
}


void runSimulation(GridWorld& world, SelfDrivingCar& sdc, NavigationSystem& nav, int ticks, int radius)
{
    cout << "Tick 0\n";
    world.visualization_full();
    cout << "\n";

    
    for (int tick = 1; tick <= ticks; ++tick) {
        cout << "Tick " << tick << "\n";

        // Update world (includes SDC update/movement exactly once).
        // SDC will auto-sense using its internal sensors because it was constructed with &world.
        world.update();

        const Position p = sdc.getPosition();
        const Position t = nav.getCurrentTarget();
        cout << "SDC pos: (" << p.x << "," << p.y << ")";
        cout << " target: (" << t.x << "," << t.y << ")";
        cout << " speed: " << speedStateToString(sdc.getSpeedState()) << "\n";
        world.visualization_pov(p, radius);
        cout << "\n";

        if (nav.reachedTarget()) {
            cout << "All GPS targets reached. Simulation complete.\n";
            break;
        }

        //terminate if out of bounds
        if (!world.isInBounds(p)) {
            cerr << "SDC exited world boundaries. Simulation terminated.\n";
            break;
        }
    }

    //debug prints commented for the simulation/uncommented for testing
    // {
    //     const Position p = sdc.getPosition();
    //     const Position t = nav.getCurrentTarget();
    //     cout << "Final SDC pos: (" << p.x << "," << p.y << ")";
    //     cout << " final target: (" << t.x << "," << t.y << ")";
    //     cout << " speed: " << speedStateToString(sdc.getSpeedState()) << "\n";
    // }

    world.visualization_full();
}


int main(int argc, char *argv[]) 
{
    options opts;
    handle_arguments(argc, argv, opts);

    if (opts.gpsTargets.empty()) {
        cerr << "ERROR: At least one GPS target is required\n";
        return 1;
    }

    ofstream logFile("oopproject_2025.log", ios::app);      //logging
    if (logFile.is_open()) {
        clog.rdbuf(logFile.rdbuf());
    }

    GridWorld world("World:1", opts.dimX, opts.dimY);  

    //rng seed 
    mt19937 rng(static_cast<unsigned>(opts.seed));

    populateWorld(world, rng, opts);

    //fusion and navigation
    SensorFusionEngine fusion(opts.minConfidenceThreshold);
    NavigationSystem nav("Nav:1", &fusion);
    nav.setTargets(opts.gpsTargets);

    //self-driving car
    Position startPos = randomPosition(rng, opts.dimX, opts.dimY);
    Direction startDir = randomDirection(rng);
    auto* sdc = new SelfDrivingCar("SDC:1", startPos, startDir, nav, &world);

    world.addObject(sdc);

    //run simulation
    runSimulation(world, *sdc, nav, opts.simulationTicks, opts.radius);

    return 0;
}