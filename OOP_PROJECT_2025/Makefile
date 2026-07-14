CXX := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -pedantic -g
TARGET := main
SRC := main.cpp Sensors.cpp GridWorld.cpp NavigationSystem.cpp SelfDrivingCar.cpp
DEPS := GridWorld.h WorldObject.h StaticObjects.h SelfDrivingCar.h Sensors.h \
		NavigationSystem.h Utils.h SensorFusionEngine.h

TESTS_TARGET := tests/tests
TESTS_SRC := tests/tests.cpp Sensors.cpp GridWorld.cpp NavigationSystem.cpp SelfDrivingCar.cpp

.PHONY: all clean run test tests

all: $(TARGET) $(TESTS_TARGET)

$(TARGET): $(SRC) $(DEPS)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(TARGET)

run: $(TARGET)
	./$(TARGET) --gps 10 20 32 15 3 3 

test: tests

tests: $(TESTS_TARGET)
	./$(TESTS_TARGET)

$(TESTS_TARGET): $(TESTS_SRC) $(DEPS)
	$(CXX) $(CXXFLAGS) $(TESTS_SRC) -o $(TESTS_TARGET)


clean:
	rm -f $(TARGET) $(TESTS_TARGET)
	rm -f oopproject_2025.log tests/tests.log
