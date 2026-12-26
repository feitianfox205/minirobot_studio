#include "robot_control/robot.hpp"
#include <chrono>
#include <thread>
#include <iostream>
int main() {
    Robot robot;
    try {
        for(int i=0;i<200;++i) {
            double d=robot.front_distance();
            std::cout<<"front distance: "<<d<<" m\n";
            if(d<0.8) break;
            robot.set_velocity(0.6,0.0);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        robot.stop();
    } catch(const std::exception &e){std::cerr<<e.what()<<'\n';try{robot.stop();}catch(...){}return 1;}
}
