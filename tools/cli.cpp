// Usage: pixelpoint <rom.gba> [--bios bios.bin] [--steps N] [--trace]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "bus.hpp"
#include "cpu.hpp"

static bool read_file(const std::string& path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <rom.gba> [--bios bios.bin] [--steps N] [--trace]\n", argv[0]);
        return 1;
    }
    std::string rom_path = argv[1], bios_path;
    long steps = 1000;
    bool trace = false;
    for (int i = 2; i < argc; i++) {
        if (!std::strcmp(argv[i], "--bios") && i + 1 < argc) bios_path = argv[++i];
        else if (!std::strcmp(argv[i], "--steps") && i + 1 < argc) steps = std::atol(argv[++i]);
        else if (!std::strcmp(argv[i], "--trace")) trace = true;
    }

    gba::Bus bus;
    gba::ARM7TDMI cpu(bus);

    std::vector<uint8_t> data;
    if (!read_file(rom_path, data)) { std::fprintf(stderr, "cannot read %s\n", rom_path.c_str()); return 1; }
    std::string err;
    if (!bus.cart.load(data, &err)) { std::fprintf(stderr, "ROM error: %s\n", err.c_str()); return 1; }
    std::printf("Title: %s  Code: %s  Maker: %s\n", bus.cart.title.c_str(), bus.cart.game_code.c_str(),
                bus.cart.maker.c_str());
    std::printf("Size: %zu bytes  Header valid: %s  Save: %s\n", bus.cart.rom.size(),
                bus.cart.header_ok ? "yes" : "NO", gba::Cartridge::save_name(bus.cart.save));

    bool have_bios = false;
    if (!bios_path.empty()) {
        std::vector<uint8_t> b;
        if (!read_file(bios_path, b) || !bus.load_bios(b)) {
            std::fprintf(stderr, "BIOS must be a 16384-byte file\n");
            return 1;
        }
        have_bios = true;
    }
    cpu.reset(!have_bios);

    for (long s = 0; s < steps; s++) {
        if (trace) {
            std::printf("%08X %s ", cpu.pc_next(), cpu.thumb ? "T" : "A");
            for (int k = 0; k < 8; k++) std::printf("r%d=%08X ", k, cpu.r[k]);
            std::printf("sp=%08X lr=%08X cpsr=%08X\n", cpu.r[13], cpu.r[14], cpu.cpsr());
        }
        bus.tick(cpu.step());
    }
    std::printf("Ran %ld steps, %llu cycles. PC=%08X CPSR=%08X\n", steps,
                (unsigned long long)cpu.total_cycles, cpu.pc_next(), cpu.cpsr());
    return 0;
}
