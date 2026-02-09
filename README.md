# C++ PID Control Tuner Library

A lightweight, header-only C++ library for control systems. Currently features a **PID Controller**, a **PT1 Low-Pass Filter**, and a **Rate Limiter**. This project is in an early stage ("Work in Progress").

## Features

* **PID Controller:** Implementation featuring Anti-Windup (Clamping), Derivative Kick Prevention, and Noise Filtering on the D-Term.
* **PT1 Element:** First-order lag element for signal filtering or process simulation.
* **Rate Limiter:** Limits the rising and falling slope of signals.
* **Cross-Platform:** Supports Windows and Linux.
* **Interactive Demo:** Test the control behavior directly in your console.

---

## Project Structure

* `include/tuner/`: Header files containing the library implementation (Header-only).
* `tests/`: Unit tests using Catch2.
* `examples/`: Interactive console demo (`demo_main.cpp`).

---

## Quick Start

How to use the PID controller in your code:

```cpp
#include "tuner/tuner.hpp"

int main() {
    using namespace controller;

    // Initialization: Kp, Tn (Reset Time), Td (Derivative Time), MinOut, MaxOut
    PID<double> myPid(0.5, 1.0, 0.0, 0.0, 1.0);
    
    double setpoint = 0.8;
    double feedback = 0.5;
    double dt = 0.01; // Time step in seconds
    
    // Calculates the control output based on inputs and time delta
    double output = myPid.calculate(feedback, setpoint, dt);
    
    return 0;
}
```

---

## Installation & Build

### Prerequisites
* C++17 Compiler (GCC, Clang, or MSVC)
* CMake (Version 3.10 or higher)

### KBuild Instructions
1. Clone the repository:
   ```bash
   git clone https://github.com/julstoeff/cpp-pid-control.git
   cd Tuner
   ```
2. Build the project:
   ```bash
   cmake -B out/build
   cmake --build out/build
   ```   
### Running the Demo
After building, you can start the interactive demo:
* Linux: `./out/build/CppPidControlDemo`
* Windows: `.\out\build\Debug\CppPidControlDemo.exe`

Controls: Arrow keys for Setpoint/Disturbance, 'Q' to Quit.

---

## Lizenz

This project is licensed under the **MIT License** – see the [LICENSE](LICENSE) file for details.