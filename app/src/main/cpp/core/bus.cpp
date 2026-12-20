#include "bus.hpp"

#include <cstring>

namespace gba {

namespace {

template <int N>
inline uint32_t le(const uint8_t* p, uint32_t off) {
    uint32_t v = 0;
    std::memcpy(&v, p + off, N);  // host is little-endian (x86, ARM64)
    return v;
}

template <int N>
inline void st(uint8_t* p, uint32_t off, uint32_t v) {
    std::memcpy(p + off, &v, N);
}

// Pick the bytes of a 32-bit latch that an N-byte read at address a would see.
template <int N>
inline uint32_t sub(uint32_t latch, uint32_t a) {
    if (N == 1) return (latch >> ((a & 3) * 8)) & 0xFF;
    if (N == 2) return (latch >> ((a & 2) * 8)) & 0xFFFF;
    return latch;
}

inline uint32_t vram_off(uint32_t a) {
    uint32_t o = a & 0x1FFFF;
    if (o >= 0x18000) o -= 0x8000;  // 0x06018000-0x0601FFFF mirrors 0x06010000-0x06017FFF
    return o;
}

}  // namespace

Bus::Bus() { reset(); }

void Bus::reset() {
    ewram.fill(0);
    iwram.fill(0);
    io.fill(0);
    pram.fill(0);
    vram.fill(0);
    oam.fill(0);
    sram.fill(0xFF);
    io[IO_KEYINPUT] = 0xFF;  // all keys released (active low)
    io[IO_KEYINPUT + 1] = 0x03;
    halted = false;
    cpu_pc = 0x08000000;
    last_fetch = 0;
    bios_latch = 0xE129F000;
}

bool Bus::load_bios(const std::vector<uint8_t>& data) {
    if (data.size() != bios.size()) return false;
    std::memcpy(bios.data(), data.data(), bios.size());
    return true;
}

// ---------------------------------------------------------------- reads

template <int N>
uint32_t Bus::rd(uint32_t a) const {
    const uint32_t al = a & ~static_cast<uint32_t>(N - 1);
    switch (a >> 24) {
        case 0x0:
            if (a >= 0x4000) return sub<N>(last_fetch, a);
            // BIOS is only readable while the CPU is executing inside it.
            if (cpu_pc < 0x4000) return le<N>(bios.data(), al);
            return sub<N>(bios_latch, a);
        case 0x2: return le<N>(ewram.data(), al & 0x3FFFF);
        case 0x3: return le<N>(iwram.data(), al & 0x7FFF);
        case 0x4: {
            uint32_t o = al & 0xFFFFFF;
            if (o >= 0x400) return sub<N>(last_fetch, a);
            uint32_t v = 0;
            for (int k = 0; k < N; k++) v |= static_cast<uint32_t>(io_read8(o + k)) << (8 * k);
            return v;
        }
        case 0x5: return le<N>(pram.data(), al & 0x3FF);
        case 0x6: return le<N>(vram.data(), vram_off(al));
        case 0x7: return le<N>(oam.data(), al & 0x3FF);
        case 0x8: case 0x9: case 0xA: case 0xB: case 0xC: case 0xD: {
            uint32_t o = al & 0x1FFFFFF;
            uint32_t v = 0;
            for (int k = 0; k < N; k++) {
                uint32_t p = o + k;
                uint32_t b;
                if (p < cart.rom.size()) {
                    b = cart.rom[p];
                } else {  // past end of ROM the bus echoes the halfword address
                    uint32_t h = (p >> 1) & 0xFFFF;
                    b = (p & 1) ? (h >> 8) : (h & 0xFF);
                }
                v |= b << (8 * k);
            }
            return v;
        }
        case 0xE: case 0xF: {
            // SRAM sits on an 8-bit bus: wider reads see the byte replicated.
            uint32_t b = sram[a & 0xFFFF];
            return N == 1 ? b : (N == 2 ? b * 0x0101u : b * 0x01010101u);
        }
        default: return sub<N>(last_fetch, a);
    }
}

// ---------------------------------------------------------------- writes

template <int N>
void Bus::wr(uint32_t a, uint32_t v) {
    const uint32_t al = a & ~static_cast<uint32_t>(N - 1);
    switch (a >> 24) {
        case 0x2: st<N>(ewram.data(), al & 0x3FFFF, v); break;
        case 0x3: st<N>(iwram.data(), al & 0x7FFF, v); break;
        case 0x4: {
            uint32_t o = al & 0xFFFFFF;
            if (o < 0x400)
                for (int k = 0; k < N; k++) io_write8(o + k, static_cast<uint8_t>(v >> (8 * k)));
            break;
        }
        case 0x5:
            if (N == 1) {  // 8-bit writes to palette write the byte to both halves
                uint32_t o = a & 0x3FE;
                pram[o] = pram[o + 1] = static_cast<uint8_t>(v);
            } else {
                st<N>(pram.data(), al & 0x3FF, v);
            }
            break;
        case 0x6:
            if (N == 1) {  // only the BG area duplicates; OBJ area ignores byte writes
                uint32_t o = vram_off(a & ~1u);
                uint32_t limit = (io[0] & 7) >= 3 ? 0x14000 : 0x10000;
                if (o < limit) vram[o] = vram[o + 1] = static_cast<uint8_t>(v);
            } else {
                st<N>(vram.data(), vram_off(al), v);
            }
            break;
        case 0x7:
            if (N != 1) st<N>(oam.data(), al & 0x3FF, v);  // byte writes to OAM are ignored
            break;
        case 0xE: case 0xF:
            // TODO(step 3): Flash/EEPROM command state machines.
            sram[a & 0xFFFF] = static_cast<uint8_t>(v >> (N == 1 ? 0 : (a & 3) * 8));
            break;
        default: break;  // BIOS, ROM and unmapped regions ignore writes
    }
}

template uint32_t Bus::rd<1>(uint32_t) const;
template uint32_t Bus::rd<2>(uint32_t) const;
template uint32_t Bus::rd<4>(uint32_t) const;
template void Bus::wr<1>(uint32_t, uint32_t);
template void Bus::wr<2>(uint32_t, uint32_t);
template void Bus::wr<4>(uint32_t, uint32_t);

// ---------------------------------------------------------------- I/O

uint8_t Bus::io_read8(uint32_t off) const { return io[off]; }

void Bus::io_write8(uint32_t off, uint8_t v) {
    switch (off) {
        case IO_IF: case IO_IF + 1: io[off] &= static_cast<uint8_t>(~v); return;  // write 1 to clear
        case IO_KEYINPUT: case IO_KEYINPUT + 1: return;                            // read-only
        case IO_HALTCNT: io[off] = v; halted = true; return;  // HALT and STOP both idle for now
        default: io[off] = v; return;
    }
}

void Bus::raise_irq(uint16_t mask) {
    io[IO_IF] |= static_cast<uint8_t>(mask);
    io[IO_IF + 1] |= static_cast<uint8_t>(mask >> 8);
}
bool Bus::irq_wake() const { return (io16(IO_IE) & io16(IO_IF)) != 0; }
bool Bus::irq_line() const { return (io[IO_IME] & 1) && irq_wake(); }

// ---------------------------------------------------------------- timing

int Bus::cycles(uint32_t a, int size, bool seq) const {
    switch (a >> 24) {
        case 0x2: return size == 4 ? 6 : 3;  // EWRAM: 16-bit bus, 2 wait states
        case 0x5: case 0x6: return size == 4 ? 2 : 1;  // 16-bit bus (no PPU contention yet)
        case 0x8: case 0x9: case 0xA: case 0xB: case 0xC: case 0xD: {
            static const int nwait[4] = {4, 3, 2, 8};
            uint16_t w = io16(IO_WAITCNT);
            int region = ((a >> 24) - 8) >> 1;  // 0 = WS0, 1 = WS1, 2 = WS2
            int n = nwait[(w >> (2 + 3 * region)) & 3];
            int s;
            if (region == 0) s = (w & 0x10) ? 1 : 2;
            else if (region == 1) s = (w & 0x80) ? 1 : 4;
            else s = (w & 0x400) ? 1 : 8;
            // TODO: game-pak prefetch buffer and the 128 KiB sequential boundary.
            if (size == 4) return (1 + (seq ? s : n)) + (1 + s);
            return 1 + (seq ? s : n);
        }
        case 0xE: case 0xF: {
            static const int nwait[4] = {4, 3, 2, 8};
            return 1 + nwait[io16(IO_WAITCNT) & 3];
        }
        default: return 1;  // BIOS, IWRAM, I/O, OAM
    }
}

}  // namespace gba
