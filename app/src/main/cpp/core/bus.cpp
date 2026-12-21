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

Bus::Bus() {
    reset();
    install_stub_bios();
}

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
    line_cycle = 0;
    vcount = 0;
    in_hblank = false;
    cpu_pc = 0x08000000;
    last_fetch = 0;
    bios_latch = 0xE129F000;
}

bool Bus::load_bios(const std::vector<uint8_t>& data) {
    if (data.size() != bios.size()) return false;
    std::memcpy(bios.data(), data.data(), bios.size());
    real_bios = true;
    return true;
}

// Minimal BIOS image used when no real BIOS is supplied. Only the exception vectors and the
// standard IRQ trampoline exist as real ARM code (words below are the genuine BIOS ones);
// SWI functions are emulated in C++ (see bios_hle.cpp).
void Bus::install_stub_bios() {
    bios.fill(0);
    auto put = [&](uint32_t addr, uint32_t w) { std::memcpy(&bios[addr], &w, 4); };
    const uint32_t spin = 0xEAFFFFFE;  // B .
    for (uint32_t v : {0x00u, 0x04u, 0x0Cu, 0x10u, 0x14u, 0x1Cu}) put(v, spin);
    put(0x08, 0xE1B0F00E);  // MOVS PC,LR (only used if a SWI is not intercepted)
    put(0x18, 0xEA000042);  // B 0x128
    put(0x128, 0xE92D500F);  // STMFD SP!,{R0-R3,R12,LR}
    put(0x12C, 0xE3A00301);  // MOV   R0,#0x04000000
    put(0x130, 0xE28FE000);  // ADD   LR,PC,#0
    put(0x134, 0xE510F004);  // LDR   PC,[R0,#-4]   ; user handler at 0x03FFFFFC
    put(0x138, 0xE8BD500F);  // LDMFD SP!,{R0-R3,R12,LR}
    put(0x13C, 0xE25EF004);  // SUBS  PC,LR,#4
    put(0x144, 0xE55EC002);  // real BIOS word two instructions after the IRQ return; visible via BIOS open-bus (gba-tests bios #4)
    real_bios = false;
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
            // 32 KiB SRAM chips repeat twice inside the 64 KiB window; Flash chips are a full 64 KiB.
            uint32_t mask = (cart.save == SaveType::Flash512 || cart.save == SaveType::Flash1M) ? 0xFFFF : 0x7FFF;
            uint32_t b = sram[a & mask];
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
            sram[a & ((cart.save == SaveType::Flash512 || cart.save == SaveType::Flash1M) ? 0xFFFFu : 0x7FFFu)] =
                static_cast<uint8_t>(v >> (N == 1 ? 0 : (a & 3) * 8));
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

uint8_t Bus::io_read8(uint32_t off) const { return io[off]; }  // DISPSTAT/VCOUNT live in io[] and are kept current by tick()

void Bus::io_write8(uint32_t off, uint8_t v) {
    switch (off) {
        case IO_IF: case IO_IF + 1: io[off] &= static_cast<uint8_t>(~v); return;  // write 1 to clear
        case IO_KEYINPUT: case IO_KEYINPUT + 1: return;                            // read-only
        case IO_DISPSTAT: io[off] = static_cast<uint8_t>((v & 0x38) | (io[off] & 0x07)); update_vcount_flag(); return;
        case IO_DISPSTAT + 1: io[off] = v; update_vcount_flag(); return;           // LYC
        case IO_VCOUNT: case IO_VCOUNT + 1: return;                                // read-only
        case IO_HALTCNT: io[off] = v; halted = true; return;  // HALT and STOP both idle for now
        default: io[off] = v; return;
    }
}

void Bus::update_vcount_flag() {
    bool match = vcount == io[IO_DISPSTAT + 1];
    bool was = io[IO_DISPSTAT] & 4;
    if (match) io[IO_DISPSTAT] |= 4;
    else io[IO_DISPSTAT] &= static_cast<uint8_t>(~4);
    if (match && !was && (io[IO_DISPSTAT] & 0x20)) raise_irq(1u << 2);
}

void Bus::tick(int cycles) {
    line_cycle += static_cast<uint32_t>(cycles);
    for (;;) {
        if (!in_hblank) {
            if (line_cycle < 1008) break;
            in_hblank = true;
            io[IO_DISPSTAT] |= 2;
            // TODO(verify with test ROMs): HBlank IRQ is raised on all 228 lines here (as mGBA does).
            if (io[IO_DISPSTAT] & 0x10) raise_irq(1u << 1);
        } else {
            if (line_cycle < 1232) break;
            line_cycle -= 1232;
            in_hblank = false;
            io[IO_DISPSTAT] &= static_cast<uint8_t>(~2);
            vcount = static_cast<uint16_t>((vcount + 1) % 228);
            io[IO_VCOUNT] = static_cast<uint8_t>(vcount);
            if (vcount == 160) {
                io[IO_DISPSTAT] |= 1;
                if (io[IO_DISPSTAT] & 0x08) raise_irq(1u << 0);
            } else if (vcount == 227) {
                io[IO_DISPSTAT] &= static_cast<uint8_t>(~1);
            }
            update_vcount_flag();
        }
    }
}

int Bus::cycles_to_next_event() const {
    int c = in_hblank ? 1232 - static_cast<int>(line_cycle) : 1008 - static_cast<int>(line_cycle);
    return c < 1 ? 1 : c;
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
