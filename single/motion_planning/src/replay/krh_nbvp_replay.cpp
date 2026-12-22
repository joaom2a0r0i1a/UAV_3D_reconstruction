#include "motion_planning/KRH_NBVP/KRH_NBVP.h"
#include "replay_driver.h"

int main(int argc, char** argv) {
    return replay_driver::run<KRH_NBVP>(argc, argv, "planner_node", STATE_PLANNING, STATE_STOPPED);
}
