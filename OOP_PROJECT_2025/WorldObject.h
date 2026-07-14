#pragma once

#include <iostream>
#include <string>
using namespace std;

struct Position {
    int x;
    int y;
};

enum class Direction { UP, DOWN, LEFT, RIGHT, UNKNOWN };

class WorldObject {
    protected:
        string id;
        char symbol;
        Position pos;
    public:
        WorldObject(string id, char symbol, Position pos) : id(id), symbol(symbol), pos(pos) {}
        virtual~WorldObject() {}

        Position getPosition() const { return pos; }
        char getSymbol() const { return symbol; }
        string getId() const { return id; }
        void setPosition(Position p) { pos = p; }
        virtual void update() {}
};

class StaticObject : public WorldObject {
    public:
        StaticObject(string id, char symbol, Position pos) : WorldObject(id, symbol, pos) {}
        ~StaticObject() {}
};

class MovingObject : public WorldObject {
    protected: 
        Direction dir;
        int speed;

    public: 
        MovingObject(string id, char symbol, Position pos, Direction dir, int speed) 
        : WorldObject(id, symbol, pos), dir(dir), speed(speed) 
        {
            auto dirToStr = [](Direction d) -> const char * {
                switch (d) {
                    case Direction::UP: return "UP";
                    case Direction::DOWN: return "DOWN";
                    case Direction::LEFT: return "LEFT";
                    case Direction::RIGHT: return "RIGHT";
                    default: return "UNKNOWN";
                }
            };
            clog << "[+VEHICLE:<" << id << ">] Created at (" << pos.x << "," << pos.y << ") facing <" 
                 << dirToStr(dir) << "> with speed " << speed << " units/tick" << endl;
        }

        ~MovingObject() 
        {
            switch (symbol) {
                case 'C': clog << "[-CAR:<" << id << ">] Being scrapped..." << endl;  break;
                case 'B': clog << "[-BIKE:<" << id << ">] Riding off into the sunset..." << endl; break;
                default: clog << "[-VEHICLE:<" << id << ">] Moving object being removed..." << endl; break;
            }
        }

        Direction getDirection() const { return dir; }
        int getSpeed() const { return speed; }
        void setDirection(Direction d) { dir = d; }

        virtual void update() override
        {
            for (int i = 0; i < speed; ++i) {
                switch (dir) {
                    case Direction::UP: pos.y++; break;
                    case Direction::DOWN: pos.y--; break;
                    case Direction::LEFT: pos.x--; break;
                    case Direction::RIGHT: pos.x++; break;
                    case Direction::UNKNOWN: break;
                }
            }
        }
};

