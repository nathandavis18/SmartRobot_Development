#include <avr/wdt.h>
#include "SmartRobot.h"

SmartRobot robot;
void setup() {
	robot.SmartRobotInit();
}

void loop() {
	robot.handle_incoming_data();
    if (robot.isMoving)
        robot.updateDistanceData();
}
