// Headless runner for jsmolka's gba-tests style ROMs: runs until the CPU parks in an idle loop,
// then reports r12 (0 = all tests passed, otherwise the number of the first failed test).
// Usage: romtest <rom.gba> [max_million_cycles]
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <vector>

#include "bus.hpp"
#include "cpu.hpp"

int main(int argc, char** argv) {
    if (argc < 2) { std::fprintf(stderr, "usage: %s rom.gba [max_million_cycles]\n", argv[0]); return 2; }
    std::ifstream f(argv[1], std::ios::binary);
    std::vector<uint8_t> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    uint64_t limit = (argc > 2 ? std::atoll(argv[2]) : 400) * 1000000ull;
    gba::Bus bus;
    gba::ARM7TDMI cpu(bus);
    std::string err;
    if (!bus.cart.load(data, &err)) { std::fprintf(stderr, "bad ROM: %s\n", err.c_str()); return 2; }
    cpu.reset(true);
    uint32_t last_pc = 0; int same = 0;
    while (cpu.total_cycles < limit) {
        uint32_t pc = cpu.pc_next();
        bus.tick(cpu.step());
        if (cpu.pc_next() == pc && pc == last_pc) { if (++same > 2000) break; }
        else same = 0;
        last_pc = pc;
        if (cpu.undef_count) { std::printf("UNDEFINED at %08X op %08X\n", cpu.undef_pc, cpu.undef_op); break; }
    }
    std::printf("%s: pc=%08X r12=%u cycles=%llu mode=%02X unimplemented_swi=%d\n", argv[1], cpu.pc_next(), cpu.r[12],
                (unsigned long long)cpu.total_cycles, cpu.mode, cpu.last_unimpl_swi);
    return cpu.r[12] == 0 ? 0 : 1;
}
