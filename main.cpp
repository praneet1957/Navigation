#include "comm.h"
#include "navigator.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto comm = Comm::getInstance();
    Navigator navigator;

    rclcpp::spin(comm);

    rclcpp::shutdown();
    return 0;
}