#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "tuner/tuner.hpp" 

using Catch::Matchers::WithinAbs;
using namespace controller;

TEST_CASE("PID Controller - Deterministic Tests", "[pid]") {
    
    SECTION("Proportional response") {
        // Kp=0.5, Rest=0, Output [0, 1]
        PID<double> pid(0.5, 0.0, 0.0, 0.0, 1.0);
        
        // Error = 0.8 - 0.4 = 0.4. P-Term = 0.5 * 0.4 = 0.2
        double out = pid.calculate(0.4, 0.8, 0.01); 
        REQUIRE_THAT(out, WithinAbs(0.2, 0.0001));
    }


    SECTION("Derivative kick prevention and filtering") {
        PID<double> pid(1.0, 0.0, 1.0, -100.0, 100.0);
        pid.enableDFilter(10.0);

        // First run initializes lastInput
        (void)pid.calculate(10.0, 10.0, 0.1);
        
        // Step in input (PV) from 10 to 11 (dt=0.1)
        // raw_derivative = (11-10)/0.1 = 10
        // D-Term opposes change (negative) when input rises
        double out = pid.calculate(11.0, 10.0, 0.1);
        
        REQUIRE(out < 0.0); // D-Term must counteract
    }
}

TEST_CASE("PT1 Filter - Time Constant Validation", "[pt1]") {
    
    SECTION("Step response") {
        double T = 1.0;
        double dt = 0.001; // Small time step
        Pt1<double> filter(T, 1.0);
        
        double out = 0.0;
        // Simulate for 1.0 second (T)
        for(int i = 0; i < 1000; ++i) {
            out = filter.filteredOut(1.0, dt);
        }
        
        // Now it will be ~0.632
        REQUIRE_THAT(out, WithinAbs(0.632, 0.001));
    }

    SECTION("Pass-through if T=0") {
        Pt1<double> filter(0.0, 1.0);
        REQUIRE(filter.filteredOut(5.0, 0.1) == 5.0);
    }
}

TEST_CASE("RateLimiter - Exact Slope Control", "[limiter]") {
    // Rising: max 1.0 per second, Falling: max 2.0 per second
    RateLimiter<double> limiter(1.0, 2.0); 

    SECTION("Linear rising") {
        // Start at 0
        limiter.limitedOut(0.0, 0.0); 
        
        // After 0.5 seconds, value towards target 10.0 should be limited to 0.5
        double out = limiter.limitedOut(10.0, 0.5);
        REQUIRE_THAT(out, WithinAbs(0.5, 0.0001));
        
        // After another 0.5 seconds, it should reach 1.0
        out = limiter.limitedOut(10.0, 0.5);
        REQUIRE_THAT(out, WithinAbs(1.0, 0.0001));
    }

    SECTION("Linear falling") {
        limiter.limitedOut(10.0, 0.0); // Start at 10
        
        // Fall rate 2.0/s, dt=0.5s -> Drop by 1.0
        double out = limiter.limitedOut(0.0, 0.5);
        REQUIRE_THAT(out, WithinAbs(9.0, 0.0001));
    }
}