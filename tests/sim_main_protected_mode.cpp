#include "Vtb_protected_mode.h"
#include "verilated.h"

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    // The testbench opens the requested VCD using $dumpfile and $dumpvars.
    Verilated::traceEverOn(Verilated::commandArgsPlusMatch("trace")[0] != '\0');
    Vtb_protected_mode* top = new Vtb_protected_mode;

    while (!Verilated::gotFinish()) {
        top->eval();
        Verilated::timeInc(1);
    }

    delete top;
    return 0;
}
