#include <cstdint>
#include "delivery_trace.hpp"
int main() { for(unsigned code=3;code<=8;code++) delivery::mark(code); _exit(73); }
