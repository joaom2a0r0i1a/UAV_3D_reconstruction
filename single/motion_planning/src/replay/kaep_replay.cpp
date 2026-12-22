#include "motion_planning/KAEP/KAEP.h"
#include "replay_driver.h"

int main(int argc, char** argv) {
    return replay_driver::run<KAEP>(argc, argv, "planner_node", STATE_PLANNING, STATE_STOPPED);
}
