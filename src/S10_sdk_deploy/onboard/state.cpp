// A single translation unit shares the Eigen headers between the entry
// point and the hardware parameters. Policy gains stay separate.
#include "../state_machine/parameters/s10_control_parameters.cpp"
#include "../main.cpp"
