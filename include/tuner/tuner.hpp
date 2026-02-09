#pragma once

#include <algorithm>
#include <cmath>

namespace controller {

//
// HELPER FUNCTIONS
// Helper functions for signal processing
//

// Scales a value x from a source range [x1, x2] to a target range [y1, y2].
// Includes clamping to the target range.
template <typename T>
T scale(T x, T x1, T x2, T y1 = static_cast<T>(0), T y2 = static_cast<T>(1)) {
    if (std::abs(x2 - x1) < static_cast<T>(1e-9)) {
        return y1;
    }

    T factor = (y2 - y1) / (x2 - x1);
    T result = y1 + (x - x1) * factor;

    return std::clamp(result, std::min(y1, y2), std::max(y1, y2));    
}

// =============================================================================
// PID CONTROLLER
// =============================================================================

// Implements a PID controller with:
// - Anti-Windup (Dynamic clamping of the I-component)
// - Derivative Kick Prevention (D-component based on Process Variable/Input)
// - Low-pass filtered D-component
template <typename T>
class PID {
public:
    PID(T Kp, T Tn, T Td, T minOut, T maxOut);

    // Calculates the new control output.
    // input Current process variable (PV / Feedback)
    // setpoint Desired target value (SP)
    // dt Time delta since last call in seconds
    // Calculated control output (MV)
    [[nodiscard]] T calculate(T input, T setpoint, T dt);

    void setGains(T Kp, T Tn, T Td);
    void setLimits(T minOut, T maxOut);
    void reset();

    void enableDFilter(T N = static_cast<T>(10.0));
    void disableDFilter();

private:
    // Controller Parameters
    T Kp_ = {};
    T Tn_ = {}; // Reset time (Integral action time) in s
    T Td_ = {}; // Derivative time in s

    // D-Term Filtering
    bool useDFilter_ = true;     
    T dFilterN_     = static_cast<T>(10.0);   
    T dFiltered_    = {};

    // Limits
    T minOut_ = {};
    T maxOut_ = {};

    // State Variables
    T integral_  = {};
    T lastInput_ = {};
    bool isFirstRun_ = true;
};

// --- PID Implementation ---

template <typename T>
PID<T>::PID(T Kp, T Tn, T Td, T minOut, T maxOut)
    : Kp_(Kp), Tn_(Tn), Td_(Td), minOut_(minOut), maxOut_(maxOut) {
    reset();
}

template <typename T>
void PID<T>::setGains(T Kp, T Tn, T Td) {
    Kp_ = Kp;
    Tn_ = Tn;
    Td_ = Td;
}

template <typename T>
void PID<T>::setLimits(T minOut, T maxOut) {
    minOut_ = minOut;
    maxOut_ = maxOut;
}

template <typename T>
void PID<T>::reset() {
    integral_   = static_cast<T>(0);
    lastInput_  = static_cast<T>(0);
    dFiltered_  = static_cast<T>(0);
    isFirstRun_ = true;
}

template <typename T>
void PID<T>::enableDFilter(T N) {
    useDFilter_ = true;
    dFilterN_   = N;
}

template <typename T>
void PID<T>::disableDFilter() {
    useDFilter_ = false;
}

template <typename T>
T PID<T>::calculate(T input, T setpoint, T dt) {
    if (dt <= static_cast<T>(0)) {
        return std::clamp(integral_, minOut_, maxOut_);
    }

    T error = setpoint - input;

    // --- P ---
    T p_out = Kp_ * error;

    // --- I with Anti-Windup ---
    if (Tn_ > static_cast<T>(0)) {
        T ki_eff = Kp_ / Tn_;
        integral_ += ki_eff * error * dt;

        T iMin = minOut_ - p_out;
        T iMax = maxOut_ - p_out;
        integral_ = std::clamp(integral_, iMin, iMax);
    } else {
        integral_ = static_cast<T>(0);
    }

    // --- D ---
    T d_out = static_cast<T>(0);

    if (Td_ > static_cast<T>(0) && !isFirstRun_) {
        T raw_derivative = (input - lastInput_) / dt;

        if (useDFilter_) {
            // low pass filter for D
            T alpha = dt / (Td_ / dFilterN_ + dt);
            dFiltered_ += alpha * (raw_derivative - dFiltered_);
            d_out = -(Kp_ * Td_) * dFiltered_;
        } else {
            d_out = -(Kp_ * Td_) * raw_derivative;
        }
    }
    
    lastInput_  = input;
    isFirstRun_ = false;

    T output = p_out + integral_ + d_out;
    return std::clamp(output, minOut_, maxOut_);
}


// =============================================================================
// PT1 LOW PASS FILTER
// =============================================================================

// Implements a first-order lag element (Low-pass filter).
template <typename T>
class Pt1 {
public:
    Pt1(T time, T K);

    // Calculates the filtered output.
    // in Input signal
    // dt Time delta
    //  Filtered output
    T filteredOut(T in, T dt);

private:
    T time_ = {}; // Time constant T in s
    T K_    = {}; // Gain factor K
    T out_  = {}; // Current filter state
};

// --- Pt1 Implementation ---

template <typename T>
Pt1<T>::Pt1(T time, T K) : time_(time), K_(K) {}

template <typename T>
T Pt1<T>::filteredOut(T in, T dt) {
    if (time_ > static_cast<T>(0)) {
        // Discretization using Euler-Forward
        T factor = std::min(static_cast<T>(1.0), dt / time_);
        out_ = out_ + (in * K_ - out_) * factor;
    } else {
        out_ = K_ * in;
    }

    return out_;
}


// =============================================================================
// RATE LIMITER (RAMP)
// =============================================================================

// Limits the slope (rate of change) of a signal.
template <typename T>
class RateLimiter {
public:
    RateLimiter(T maxRisingRate, T maxFallingRate);

    // Calculates the rate-limited output.
    // Desired target value
    // dt Time delta
    // The limited output value
    T limitedOut(T input, T dt);

private:
    T maxRisingRate_  = {};
    T maxFallingRate_ = {};
    T lastOutput_     = {};
    bool isFirstRun_  = true;
};

// --- RateLimiter Implementation ---

template <typename T>
RateLimiter<T>::RateLimiter(T maxRisingRate, T maxFallingRate)     
    : maxRisingRate_(maxRisingRate), maxFallingRate_(maxFallingRate) {}

template <typename T>
T RateLimiter<T>::limitedOut(T input, T dt) {
   if (isFirstRun_) {
        lastOutput_ = input;
        isFirstRun_ = false;
        return lastOutput_;
    }

    if (dt <= static_cast<T>(0)) {
        return lastOutput_;
    }

    T diff = input - lastOutput_;

    // calculate maximum allowed change for this step
    T maxRising  = std::abs(maxRisingRate_) * dt;
    T maxFalling = -std::abs(maxFallingRate_) * dt;

    if (diff > maxRising) {
        diff = maxRising;
    } else if (diff < maxFalling) {
        diff = maxFalling;
    }

    lastOutput_ += diff;
    return lastOutput_;
}

} // namespace controller