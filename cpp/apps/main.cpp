#include <iostream>

#include "kf/experiment.hpp"
#include "kf/matrix.hpp"
#include "kf/precision.hpp"

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    std::cout << "kfstab: build OK\n";

    // instantiate experiement classes 
    kf::Experiment<kf::float16_t> experiment16; // Kalman filter with 16-bit floats
    kf::Experiment<kf::float32_t> experiment32; // Kalman filter with 32-bit floats
    kf::Experiment<kf::float64_t> experiment64; // Kalman filter with 64-bit floats

    // run experiments
    experiment16.run();
    experiment32.run();
    experiment64.run();

    // TODO: make multithreaded in a mutex queue with readings and measurments coming in irregularly.

    return 0;
}
