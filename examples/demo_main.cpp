#include <iostream>
#include <iomanip>
#include <thread>
#include <chrono>
#include <string>
#include <algorithm> 

#include "key.hpp"
#include "tuner/tuner.hpp"
#include "timer.hpp"
#include <cmath>


namespace Config {
    constexpr int BarWidth = 31;
}

void printBar(std::string label, double value_pu, double min = 0.0, double max = 1.0){

    std::cout << std::fixed << std::setprecision(3);;

    double normalized = (value_pu - min) / (max - min);
    int pos = static_cast<int>(std::round((Config::BarWidth - 1) * std::clamp(normalized, 0.0, 1.0)));
    std::cout << std::left << std::setw(8) << label;
    std::cout << "|";

    for(int i = 0; i < Config::BarWidth; i++ ){
        if (i == pos)
        {
            std::cout << "0";
        }else{
            std::cout << "-";
        }
    }
    std::cout << "| val: " << value_pu << "\n";
}

void printUI(double setpoint, double feedback, double out, double disturbance, double filtered){
    std::cout << "\033[5F"; 

    printBar("SET", setpoint); 
    printBar("PT1", filtered); 
    printBar("ERR", disturbance, -0.5, 0.5);
    printBar("IN", feedback);
    printBar("OUT", out);
    
}

int main() {

    TimeStep<double> timer;

    controller::Pt1<double> pt1(2.0, 1.0);
    controller::PID<double> pid(0.5, 1.0, 0.0, 0.0, 1.0);
    controller::RateLimiter<double> limit(0.05, -0.05);

    
    Input::ScopedTermMode termMode;


    const std::string YELLOW = "\033[1;33m";
    const std::string RESET  = "\033[0m";

    std::cout << "Controls: " 
        << YELLOW << "↑/↓" << RESET << " Setpoint  •  " 
        << YELLOW << "←/→" << RESET << " Disturbance  •  " 
        << YELLOW << "q"   << RESET << " Quit\n";    
        
    std::cout << "\n\n\n\n\n";


    double setpoint = 0.0;
    double setpointLimit = 0.0;
    double feedback = 0.0;
    double out = 0.0;
    double disturbance = 0.0;


    while (true) {
        auto dt = timer.getDeltaTime();

        setpointLimit  = limit.limitedOut(setpoint, dt);

        // Two different ways to simulate error/system response
        // feedback = pt1.filteredOut(std::clamp(out + disturbance, 0.0, 1.0));
        feedback = pt1.filteredOut(out, dt) + disturbance;
      
        out = pid.calculate(feedback, setpointLimit, dt);

        auto input = Input::getKeyInput();
        
        if (input == Input::Key::Exit) break;
        
        if (input) {
            switch (*input) {
                case Input::Key::Up: setpoint += 0.01; break;
                case Input::Key::Down: setpoint -= 0.01; break;
                case Input::Key::Right: disturbance += 0.01; break;
                case Input::Key::Left: disturbance -= 0.01; break;
                case Input::Key::Exit: break;
            }
            setpoint = std::clamp(setpoint, 0.0, 1.0);
            disturbance = std::clamp(disturbance, -0.5, 0.5);
        }
                            

        printUI(setpoint, feedback, out, disturbance, setpointLimit);

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    
    return 0;
}