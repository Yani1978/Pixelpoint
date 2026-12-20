#pragma once
#include <array>
#include <cstdint>
#include <vector>

#include "cartridge.hpp"

namespace gba {

// I/O register offsets (relative to 0x04000000)
constexpr uint32_t IO_DISPSTAT = 0x004;
constexpr uint32_t IO_VCOUNT = 0x006;
constexpr uint32_t IO_KEYINPUT = 0x130;
constexpr uint32_t IO_IE = 0x200;
constexpr uint32_t IO_IF = 0x202;
constexpr uint32_t IO_WAITCNT = 0x204;
constexpr uint32_t IO_IME = 0x208;
constexpr uint32_t IO_POSTFLG = 0x300;
constexpr uint32_t IO_HALTCNT = 0x301;

class Bus {
public:
    Bus();
    void reset();
    bool load_bios(const std::vector<uint8_t>& data);  // must be exactly 16 KiB
    bool real_bios = false;  // false = built-in stub BIOS (vectors + IRQ handler) with HLE SWI functions

    // Video timing: 228 lines * 1232 cycles (1008 draw + 224 HBlank). Call after every CPU step.
    void tick(int cycles);
    int cycles_to_next_event() const;  // cycles until the next HBlank start / line end (>= 1)

    // Aligned-by-hardware accessors (low address bits are ignored for 16/32-bit).
    uint8_t read8(uint32_t a) const { return static_cast<uint8_t>(rd<1>(a)); }
    uint16_t read16(uint32_t a) const { return static_cast<uint16_t>(rd<2>(a)); }
    uint32_t read32(uint32_t a) const { return rd<4>(a); }
    void write8(uint32_t a, uint8_t v) { wr<1>(a, v); }
    void write16(uint32_t a, uint16_t v) { wr<2>(a, v); }
    void write32(uint32_t a, uint32_t v) { wr<4>(a, v); }

    // Cycle cost of one access (size in bytes, seq = sequential access).
    int cycles(uint32_t a, int size, bool seq) const;

    // Interrupt controller
    void raise_irq(uint16_t mask);                // set bits in IF
    bool irq_line() const;                        // IME && (IE & IF)
    bool irq_wake() const;                        // (IE & IF) != 0, wakes HALT
    bool halted = false;

    // CPU -> bus hints used for BIOS read protection and open bus.
    uint32_t cpu_pc = 0x08000000;
    uint32_t last_fetch = 0;
    uint32_t bios_latch = 0xE129F000;  // value after startup (see GBATEK)

    // Memory (public so the CPU tests and later the PPU can use it directly).
    std::array<uint8_t, 0x4000> bios{};
    std::array<uint8_t, 0x40000> ewram{};
    std::array<uint8_t, 0x8000> iwram{};
    std::array<uint8_t, 0x400> io{};
    std::array<uint8_t, 0x400> pram{};
    std::array<uint8_t, 0x18000> vram{};
    std::array<uint8_t, 0x400> oam{};
    std::array<uint8_t, 0x10000> sram{};
    Cartridge cart;

    // Pressed-keys bitmask (A,B,Select,Start,Right,Left,Up,Down,R,L = bits 0-9); KEYINPUT is active low.
    void set_keys(uint16_t pressed) {
        uint16_t v = static_cast<uint16_t>(~pressed & 0x3FF);
        io[IO_KEYINPUT] = static_cast<uint8_t>(v);
        io[IO_KEYINPUT + 1] = static_cast<uint8_t>(v >> 8);
    }

    uint32_t line_cycle = 0;
    uint16_t vcount = 0;
    bool in_hblank = false;

    uint16_t io16(uint32_t off) const { return static_cast<uint16_t>(io[off] | (io[off + 1] << 8)); }

private:
    template <int N> uint32_t rd(uint32_t a) const;
    template <int N> void wr(uint32_t a, uint32_t v);
    uint8_t io_read8(uint32_t off) const;
    void io_write8(uint32_t off, uint8_t v);
    void install_stub_bios();
    void update_vcount_flag();
};

}  // namespace gba
