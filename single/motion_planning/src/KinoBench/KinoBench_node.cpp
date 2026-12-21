#include <ros/ros.h>
#include "motion_planning/KinoBench/KinoBench.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "KinoBench");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    KinoBench bench(nh, nh_private);
    ros::spin();
    return 0;
}
