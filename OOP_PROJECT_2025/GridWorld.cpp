#include "GridWorld.h"
#include "Utils.h"

#include <algorithm>

GridWorld::GridWorld(string id, int dimX, int dimY)
    : id(id), dimX(dimX), dimY(dimY), rng(std::random_device{}()), nextCarId(0), nextBikeId(0)
{
    clog << "[+WORLD:<" << id << ">] Reticulating splines - Hello, world!" << endl;
    grid.resize(dimX, vector<Cell>(dimY));          //grid[dimX][dimY]
}

int extractIdNumber(const string &id, const string &prefix)         //Car:1 -> 1 (find the id number after the prefix)
{
    if (id.rfind(prefix, 0) != 0) return -1;

    int value = 0;
    bool hasDigit = false;
    for (size_t i = prefix.size(); i < id.size(); ++i) {
        char c = id[i];
        if (c < '0' || c > '9') return -1;
        hasDigit = true;
        value = value * 10 + (c - '0');
    }
    return hasDigit ? value : -1;
}

GridWorld::~GridWorld()
{
    clog << "[-WORLD:<" << id << ">] Goodbye, cruel world!" << endl;
    for (auto *obj : objects) {
        delete obj;
    }
}

void GridWorld::addObject(WorldObject *obj)
{
    objects.push_back(obj);
    Position pos = obj->getPosition();
    if (isInBounds(pos)) {
        grid[pos.x][pos.y].push_back(obj);
    }

    if (obj->getSymbol() == 'C') {
        int idNum = extractIdNumber(obj->getId(), "Car:");
        if (idNum >= 0) {
            nextCarId = std::max(nextCarId, idNum + 1);
        }
    }
    else if (obj->getSymbol() == 'B') {
        int idNum = extractIdNumber(obj->getId(), "Bike:");
        if (idNum >= 0) {
            nextBikeId = std::max(nextBikeId, idNum + 1);
        }
    }
}

void GridWorld::update()
{
    for (auto &col: grid) {
        for (auto &cell: col) {
            cell.clear();
        }
    }

    //update objects
    for (size_t i = 0; i < objects.size(); ++i) {
        WorldObject *obj = objects[i];
        obj->update();
        Position pos = obj->getPosition();

        if (!isInBounds(pos)) {
            auto *moving = dynamic_cast<MovingObject *>(obj);
            const bool isCar = (obj->getSymbol() == 'C');
            const bool isBike = (obj->getSymbol() == 'B');

            if (moving && (isCar || isBike)) {
                Position respawnPos = randomPosition(rng, dimX, dimY);
                Direction respawnDir = randomDirection(rng);
                int speed = isCar ? 1 : 2;
                string id = isCar ? ("Car:" + std::to_string(nextCarId++)) : ("Bike:" + std::to_string(nextBikeId++));

                WorldObject *newObj = new MovingObject(id, obj->getSymbol(), respawnPos, respawnDir, speed);
                delete obj;
                objects[i] = newObj;
                obj = newObj;
                pos = respawnPos;
            }
        }

        if (isInBounds(pos)) {
            grid[pos.x][pos.y].push_back(obj);
        }
    }
}

void GridWorld::visualization_full() const
{
    //top border (Outside Bounds -> 'X')
    for (int i = 0; i < dimX + 2; ++i) {
        cout << "X ";
    }
    cout << endl;

    for (int y = dimY - 1; y >= 0; --y) {
        //left border
        cout << "X ";

        for (int x = 0; x < dimX; ++x) {
            if (grid[x][y].empty()) {
                cout << ". ";
            } 
            else {
                //choose glyph by priority:
                //@ (Self-Driving Car) > R > Y > S > B > C > G > P > ?
                //Empty cell handled above, Outside bounds handled by border
                char chosen = '?';
                int bestRank = 1000;

                auto rank = [](char c) -> int {
                    switch (c) {
                        case '@': return 0;     //self-driving car
                        case 'R': return 3;     //red light
                        case 'Y': return 4;     //yellow light
                        case 'S': return 5;     //stop sign
                        case 'B': return 6;     //moving bike
                        case 'C': return 7;     //moving car
                        case 'G': return 8;     //green light
                        case 'P': return 9;     //parked car
                        case '?': return 10;    //uknown
                        default:   return 10;   //should not happen
                    }
                };

                for (auto *obj : grid[x][y]) {
                    char sym = obj->getSymbol();
                    int r = rank(sym);
                    if (r < bestRank) {
                        bestRank = r;
                        chosen = sym;
                    }
                }

                cout << chosen << " ";
            }
        }

        //right border
        cout << "X" << endl;
    }

    //bottom border
    for (int i = 0; i < dimX + 2; ++i) {
        cout << "X ";
    }
    cout << endl;
}

bool GridWorld::isInBounds(Position pos) const
{
    return (pos.x >= 0 && pos.x < dimX && pos.y >= 0 && pos.y < dimY);
}

vector<WorldObject*> GridWorld::getCell(Position pos) const
{
    return grid[pos.x][pos.y];
}

void GridWorld::visualization_pov(const Position &carPos, int radius) const 
{
    for (int y = carPos.y + radius; y >= carPos.y - radius; --y) {
        for (int x = carPos.x - radius; x <= carPos.x + radius; ++x) {
            Position pos{x, y};
            if (!isInBounds(pos)) {
                cout << "X ";
            }
            else if (grid[x][y].empty()) {
                cout << ". ";
            }
            else {
                //choose glyph by priority:
                //@ (Self-Driving Car) > R > Y > S > B > C > G > P > ?
                //Empty cell handled above, Outside bounds handled by border
                char chosen = '?';
                int bestRank = 1000;

                auto rank = [](char c) -> int {
                    switch (c) {
                        case '@': return 0;     //self-driving car
                        case 'R': return 3;     //red light
                        case 'Y': return 4;     //yellow light
                        case 'S': return 5;     //stop sign
                        case 'B': return 6;     //moving bike
                        case 'C': return 7;     //moving car
                        case 'G': return 8;     //green light
                        case 'P': return 9;     //parked car
                        case '?': return 10;    //uknown
                        default:   return 10;   //should not happen
                    }
                };

                for (auto *obj : grid[x][y]) {
                    char sym = obj->getSymbol();
                    int r = rank(sym);
                    if (r < bestRank) {
                        bestRank = r;
                        chosen = sym;
                    }
                }

                cout << chosen << " ";
            }
        }
        cout << endl;
    }
}