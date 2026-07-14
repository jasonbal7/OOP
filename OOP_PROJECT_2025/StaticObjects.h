#pragma once

#include "WorldObject.h"
#include "Utils.h"

class TrafficLight : public StaticObject { 
    private: 
        LightColour c;
        int tick;

        void applyTick()
        {
            if (tick < 4) {
                c = LightColour::RED;
            }
            else if (tick < 12) {
                c = LightColour::GREEN;
            }
            else {
                c = LightColour::YELLOW;
            }
            symbol = symbolFor(c);
        }

        char symbolFor(LightColour colour)
        {
            switch (colour) {
                case LightColour::RED: return 'R';
                case LightColour::GREEN: return 'G';
                case LightColour::YELLOW: return 'Y';
            }
            return ' ';
        }
    public:
        TrafficLight(string id, Position pos, LightColour init_Colour)
        : StaticObject(id, symbolFor(init_Colour), pos), c(init_Colour), tick(0) 
        {
            clog << "[+LIGHT:<" << id << ">] Traffic light initialized at (" << pos.x << "," << pos.y << ") to colour " 
                 << ColourtoString(c) << endl;
        }

        // Randomizable start: choose a starting phase in the cycle (0..13)
        // 0..3 => RED, 4..11 => GREEN, 12..13 => YELLOW
        TrafficLight(string id, Position pos, int startTick)
        : StaticObject(id, 'R', pos), c(LightColour::RED), tick(0)
        {
            tick = ((startTick % 14) + 14) % 14;
            applyTick();
            clog << "[+LIGHT:<" << id << ">] Traffic light initialized at (" << pos.x << "," << pos.y << ") to colour "
                 << ColourtoString(c) << endl;
        }

        ~TrafficLight() 
        {
            clog << "[-LIGHT:<" << id << ">] Turning off" << endl;
        }

        LightColour getColour() const { return c; }
        void update() override {
            tick = (tick + 1) % 14;         //red->4 ticks green->8 ticks, yellow->2 ticks

            applyTick();
        }
};

class TrafficSign : public StaticObject {
    private: 
        string text;
    
    public: 
        TrafficSign(string id, Position pos, string text) : StaticObject(id, 'S', pos), text(text) 
        {
            clog << "[+SIGN:<" << id << ">] Traffic sign initialized at (" << pos.x << "," << pos.y << ") with text: " 
                 << text << endl;
        }
        ~TrafficSign() 
        {
            clog << "[-SIGN:<" << id << ">] Removing sign" << endl;
        }

        string getText() const { return text; }
};

class StationaryCar : public StaticObject {
    public:
        StationaryCar(string id, Position pos) : StaticObject(id, 'P', pos) 
        {
            clog << "[+PARKED:<" << id << ">] Parked at (" << pos.x << "," << pos.y << ")" << endl;
        }
        ~StationaryCar() 
        {
            clog << "[-PARKED:<" << id << ">] I'm being towed away!" << endl;
        }
};