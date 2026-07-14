#pragma once

#include <iostream>
#include <random>
#include <vector>
#include "WorldObject.h"

class GridWorld {
    private:
        string id;
        int dimX;
        int dimY;

        using Cell = vector<WorldObject*>;
        vector<vector<Cell>> grid;
        vector<WorldObject*> objects;
        std::mt19937 rng;
        int nextCarId;
        int nextBikeId;

    public:
        GridWorld(string id, int dimX, int dimY);
        ~GridWorld();
        void addObject(WorldObject *obj);
        void update();
        void visualization_full() const;
        void visualization_pov(const Position &carPos, int radius) const;
        bool isInBounds(Position pos) const;
        vector<WorldObject*> getCell(Position pos) const;
};