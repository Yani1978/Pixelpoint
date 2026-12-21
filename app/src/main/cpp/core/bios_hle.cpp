// High-level emulation of the GBA BIOS system calls (SWI). Used when no real BIOS file is loaded.
// Functions marked "unverified" follow GBATEK / well-known behaviour but have not yet been checked
// against hardware test ROMs; they are the first suspects if a game misbehaves.
#include <cmath>
#include <cstring>
#include <vector>

#include "cpu.hpp"

namespace gba {

namespace {

constexpr uint32_t BIOS_IF = 0x03007FF8;  // IntrWait flags (set by the game's own IRQ handler)

const int16_t* sine_table() {
    static int16_t t[256];
    static bool init = false;
    if (!init) {
        const double pi = 3.14159265358979323846;
        for (int i = 0; i < 256; i++) t[i] = static_cast<int16_t>(static_cast<int>(std::sin(i * 2.0 * pi / 256.0) * 16384.0));
        init = true;
    }
    return t;
}

int32_t arctan(int32_t i) {
    int32_t a = -((i * i) >> 14);
    int32_t b = ((0xA9 * a) >> 14) + 0x390;
    b = ((a * b) >> 14) + 0x91C;
    b = ((a * b) >> 14) + 0xFB6;
    b = ((a * b) >> 14) + 0x16AA;
    b = ((a * b) >> 14) + 0x2081;
    b = ((a * b) >> 14) + 0x3651;
    b = ((a * b) >> 14) + 0xA2F9;
    return (i * b) >> 16;
}

uint16_t arctan2(int32_t x, int32_t y) {
    if (y == 0) return x >= 0 ? 0 : 0x8000;
    if (x == 0) return y >= 0 ? 0x4000 : 0xC000;
    if (y >= 0) {
        if (x >= 0) {
            if (x >= y) return static_cast<uint16_t>(arctan((y << 14) / x));
        } else if (-x >= y) {
            return static_cast<uint16_t>(arctan((y << 14) / x) + 0x8000);
        }
        return static_cast<uint16_t>(0x4000 - arctan((x << 14) / y));
    }
    if (x <= 0) {
        if (-x >= -y) return static_cast<uint16_t>(arctan((y << 14) / x) + 0x8000);
    } else if (x >= -y) {
        return static_cast<uint16_t>(arctan((y << 14) / x) + 0x10000);
    }
    return static_cast<uint16_t>(0xC000 - arctan((x << 14) / y));
}

// Write a decompressed buffer either byte-wise (WRAM variants) or halfword-wise (VRAM variants).
void store(Bus& bus, uint32_t dst, const std::vector<uint8_t>& out, bool vram) {
    if (!vram) {
        for (size_t i = 0; i < out.size(); i++) bus.write8(dst + static_cast<uint32_t>(i), out[i]);
    } else {
        for (size_t i = 0; i < out.size(); i += 2) {
            uint16_t v = out[i] | (i + 1 < out.size() ? out[i + 1] << 8 : 0);
            bus.write16(dst + static_cast<uint32_t>(i), v);
        }
    }
}

}  // namespace

bool ARM7TDMI::hle_swi(uint32_t n) {
    cyc += 40;  // rough call overhead (real BIOS timings are not modelled yet)
    auto rd8 = [&](uint32_t a) { return bus.read8(a); };

    switch (n) {
        case 0x00: {  // SoftReset
            bool to_ram = bus.iwram[0x7FFA] != 0;  // read the return-address flag BEFORE the clear below
            for (uint32_t i = 0x7E00; i < 0x8000; i++) bus.iwram[i] = 0;
            set_cpsr(MODE_SVC); r[13] = 0x03007FE0;
            set_cpsr(MODE_IRQ); r[13] = 0x03007FA0;
            set_cpsr(MODE_SYS); r[13] = 0x03007F00;
            for (int i = 0; i < 13; i++) r[i] = 0;
            r[14] = 0;
            set_pc(to_ram ? 0x02000000 : 0x08000000);
            return true;
        }
        case 0x01: {  // RegisterRamReset (unverified: register clearing is approximate)
            uint32_t f = r[0] & 0xFF;
            if (f & 0x01) bus.ewram.fill(0);
            if (f & 0x02) std::memset(bus.iwram.data(), 0, 0x7E00);
            if (f & 0x04) bus.pram.fill(0);
            if (f & 0x08) bus.vram.fill(0);
            if (f & 0x10) bus.oam.fill(0);
            auto clear_io = [&](uint32_t from, uint32_t to) { for (uint32_t i = from; i < to; i++) bus.io[i] = 0; };
            if (f & 0x20) { clear_io(0x120, 0x130); clear_io(0x134, 0x15A); }
            if (f & 0x40) clear_io(0x60, 0xA8);
            if (f & 0x80) { clear_io(0x00, 0x04); clear_io(0x08, 0x60); clear_io(0xB0, 0x120); }
            return true;
        }
        case 0x02: case 0x03:  // Halt / Stop (Stop is treated like Halt for now)
            bus.halted = true;
            return true;
        case 0x04: case 0x05: {  // IntrWait / VBlankIntrWait
            if (!intrwait_active) {
                uint32_t discard = n == 5 ? 1 : r[0];
                intrwait_mask = (n == 5 ? 1u : r[1]) & 0xFFFF;
                if (discard) bus.write16(BIOS_IF, static_cast<uint16_t>(bus.read16(BIOS_IF) & ~intrwait_mask));
                intrwait_active = true;
            }
            bus.io[IO_IME] = 1;
            bus.io[IO_IME + 1] = 0;
            uint16_t flags = bus.read16(BIOS_IF);
            if (flags & intrwait_mask) {
                bus.write16(BIOS_IF, static_cast<uint16_t>(flags & ~intrwait_mask));
                intrwait_active = false;
                return true;
            }
            pc = exec_pc;  // not ready: sleep, then run this SWI again after the interrupt
            bus.halted = true;
            return true;
        }
        case 0x06: case 0x07: {  // Div / DivArm
            int32_t num = static_cast<int32_t>(n == 6 ? r[0] : r[1]);
            int32_t den = static_cast<int32_t>(n == 6 ? r[1] : r[0]);
            uint32_t q, rem, aq;
            if (den == 0) { q = num < 0 ? 0xFFFFFFFFu : 1u; rem = static_cast<uint32_t>(num); aq = 1; }  // unverified
            else if (den == -1 && num == INT32_MIN) { q = 0x80000000u; rem = 0; aq = 0x80000000u; }
            else {
                int32_t d = num / den;
                q = static_cast<uint32_t>(d);
                rem = static_cast<uint32_t>(num % den);
                aq = static_cast<uint32_t>(d < 0 ? -d : d);
            }
            r[0] = q; r[1] = rem; r[3] = aq;
            return true;
        }
        case 0x08: {  // Sqrt
            uint32_t v = r[0];
            uint32_t s = static_cast<uint32_t>(std::sqrt(static_cast<double>(v)));
            while (static_cast<uint64_t>(s) * s > v) s--;
            while (static_cast<uint64_t>(s + 1) * (s + 1) <= v) s++;
            r[0] = s;
            return true;
        }
        case 0x09:  // ArcTan (unverified)
            r[0] = static_cast<uint32_t>(arctan(static_cast<int32_t>(r[0])));
            return true;
        case 0x0A:  // ArcTan2 (unverified)
            r[0] = arctan2(static_cast<int32_t>(r[0]), static_cast<int32_t>(r[1]));
            return true;
        case 0x0B: case 0x0C: {  // CpuSet / CpuFastSet
            uint32_t src = r[0], dst = r[1], cnt = r[2];
            uint32_t len = cnt & 0x1FFFFF;
            bool fixed = cnt & (1u << 24);
            bool word = (n == 0x0C) || (cnt & (1u << 26));
            if (n == 0x0C) len = (len + 7) & ~7u;
            if (word) {
                src &= ~3u; dst &= ~3u;
                for (uint32_t i = 0; i < len; i++) {
                    bus.write32(dst, bus.read32(src));
                    dst += 4;
                    if (!fixed) src += 4;
                }
            } else {
                src &= ~1u; dst &= ~1u;
                for (uint32_t i = 0; i < len; i++) {
                    bus.write16(dst, bus.read16(src));
                    dst += 2;
                    if (!fixed) src += 2;
                }
            }
            cyc += static_cast<int>(len);
            return true;
        }
        case 0x0D:  // GetBiosChecksum
            r[0] = 0xBAAE187F;
            return true;
        case 0x0E: {  // BgAffineSet (unverified)
            uint32_t src = r[0], dst = r[1];
            const int16_t* T = sine_table();
            for (uint32_t k = 0; k < r[2]; k++) {
                int32_t ox = static_cast<int32_t>(bus.read32(src));
                int32_t oy = static_cast<int32_t>(bus.read32(src + 4));
                int32_t cx = static_cast<int16_t>(bus.read16(src + 8));
                int32_t cy = static_cast<int16_t>(bus.read16(src + 10));
                int32_t sx = static_cast<int16_t>(bus.read16(src + 12));
                int32_t sy = static_cast<int16_t>(bus.read16(src + 14));
                uint32_t th = (bus.read16(src + 16) >> 8) & 0xFF;
                int32_t sn = T[th], cs = T[(th + 64) & 0xFF];
                int32_t pa = (cs * sx) >> 14, pb = -((sn * sx) >> 14);
                int32_t pc = (sn * sy) >> 14, pd = (cs * sy) >> 14;
                bus.write16(dst, static_cast<uint16_t>(pa));
                bus.write16(dst + 2, static_cast<uint16_t>(pb));
                bus.write16(dst + 4, static_cast<uint16_t>(pc));
                bus.write16(dst + 6, static_cast<uint16_t>(pd));
                bus.write32(dst + 8, static_cast<uint32_t>(ox - (pa * cx + pb * cy)));
                bus.write32(dst + 12, static_cast<uint32_t>(oy - (pc * cx + pd * cy)));
                src += 20;
                dst += 16;
            }
            return true;
        }
        case 0x0F: {  // ObjAffineSet (unverified)
            uint32_t src = r[0], dst = r[1], step = r[3];
            const int16_t* T = sine_table();
            for (uint32_t k = 0; k < r[2]; k++) {
                int32_t sx = static_cast<int16_t>(bus.read16(src));
                int32_t sy = static_cast<int16_t>(bus.read16(src + 2));
                uint32_t th = (bus.read16(src + 4) >> 8) & 0xFF;
                int32_t sn = T[th], cs = T[(th + 64) & 0xFF];
                bus.write16(dst, static_cast<uint16_t>((cs * sx) >> 14));
                bus.write16(dst + step, static_cast<uint16_t>(-((sn * sx) >> 14)));
                bus.write16(dst + 2 * step, static_cast<uint16_t>((sn * sy) >> 14));
                bus.write16(dst + 3 * step, static_cast<uint16_t>((cs * sy) >> 14));
                src += 8;
                dst += 4 * step;
            }
            return true;
        }
        case 0x10: {  // BitUnPack
            uint32_t src = r[0], dst = r[1], info = r[2];
            uint32_t len = bus.read16(info);
            uint32_t sw = rd8(info + 2), dw = rd8(info + 3);
            uint32_t off = bus.read32(info + 4);
            bool zero = off >> 31;
            off &= 0x7FFFFFFF;
            if ((sw != 1 && sw != 2 && sw != 4 && sw != 8) || (dw != 1 && dw != 2 && dw != 4 && dw != 8 && dw != 16 && dw != 32))
                return true;
            uint32_t mask = (1u << sw) - 1, out = 0, ob = 0;
            for (uint32_t i = 0; i < len; i++) {
                uint32_t byte = rd8(src + i);
                for (uint32_t bp = 0; bp < 8; bp += sw) {
                    uint32_t v = (byte >> bp) & mask;
                    if (v || zero) v += off;
                    out |= v << ob;
                    ob += dw;
                    if (ob >= 32) { bus.write32(dst, out); dst += 4; out = 0; ob = 0; }
                }
            }
            return true;
        }
        case 0x11: case 0x12: {  // LZ77UnComp (WRAM / VRAM)
            uint32_t src = r[0], dst = r[1];
            uint32_t size = bus.read32(src) >> 8;
            if (size > 0x400000) return true;
            src += 4;
            std::vector<uint8_t> out;
            out.reserve(size);
            while (out.size() < size) {
                uint8_t flags = rd8(src++);
                for (int bit = 7; bit >= 0 && out.size() < size; bit--) {
                    if (flags & (1 << bit)) {
                        uint8_t b1 = rd8(src++), b2 = rd8(src++);
                        uint32_t len = (b1 >> 4) + 3, disp = (((b1 & 0xF) << 8) | b2) + 1;
                        for (uint32_t k = 0; k < len && out.size() < size; k++)
                            out.push_back(out.size() >= disp ? out[out.size() - disp] : 0);
                    } else {
                        out.push_back(rd8(src++));
                    }
                }
            }
            store(bus, dst, out, n == 0x12);
            r[0] = src; r[1] = dst + size; r[3] = 0;
            cyc += static_cast<int>(size);
            return true;
        }
        case 0x13: {  // HuffUnComp (unverified)
            uint32_t src = r[0], dst = r[1];
            uint32_t hdr = bus.read32(src);
            uint32_t bits = hdr & 0xF, size = hdr >> 8;
            if (bits == 0 || (bits != 8 && (bits & 3)) || size > 0x400000) return true;
            uint32_t tree = src + 4;
            uint32_t data = (tree + (rd8(tree) + 1u) * 2 + 3) & ~3u;
            uint32_t node = tree + 1, word = 0, nbits = 0, written = 0;
            while (written < size) {
                uint32_t w = bus.read32(data);
                data += 4;
                for (int b = 31; b >= 0 && written < size; b--) {
                    uint32_t bit = (w >> b) & 1;
                    uint8_t nd = rd8(node);
                    uint32_t child = (node & ~1u) + ((nd & 0x3Fu) + 1) * 2 + bit;
                    bool leaf = bit ? (nd & 0x40) : (nd & 0x80);
                    if (leaf) {
                        word |= (static_cast<uint32_t>(rd8(child)) & ((1u << bits) - 1)) << nbits;
                        nbits += bits;
                        if (nbits >= 32) { bus.write32(dst, word); dst += 4; written += 4; word = 0; nbits = 0; }
                        node = tree + 1;
                    } else {
                        node = child;
                    }
                }
            }
            return true;
        }
        case 0x14: case 0x15: {  // RLUnComp (WRAM / VRAM)
            uint32_t src = r[0], dst = r[1];
            uint32_t size = bus.read32(src) >> 8;
            if (size > 0x400000) return true;
            src += 4;
            std::vector<uint8_t> out;
            out.reserve(size);
            while (out.size() < size) {
                uint8_t f = rd8(src++);
                if (f & 0x80) {
                    uint32_t len = (f & 0x7F) + 3;
                    uint8_t v = rd8(src++);
                    for (uint32_t k = 0; k < len && out.size() < size; k++) out.push_back(v);
                } else {
                    uint32_t len = (f & 0x7F) + 1;
                    for (uint32_t k = 0; k < len && out.size() < size; k++) out.push_back(rd8(src++));
                }
            }
            store(bus, dst, out, n == 0x15);
            r[0] = src; r[1] = dst + size;
            cyc += static_cast<int>(size);
            return true;
        }
        case 0x16: case 0x17: case 0x18: {  // Diff 8-bit (WRAM / VRAM), Diff 16-bit
            uint32_t src = r[0], dst = r[1];
            uint32_t size = bus.read32(src) >> 8;
            if (size > 0x400000) return true;
            src += 4;
            std::vector<uint8_t> out;
            if (n == 0x18) {
                uint16_t acc = 0;
                for (uint32_t i = 0; i < size; i += 2) {
                    acc = static_cast<uint16_t>(acc + bus.read16(src + i));
                    out.push_back(static_cast<uint8_t>(acc));
                    out.push_back(static_cast<uint8_t>(acc >> 8));
                }
            } else {
                uint8_t acc = 0;
                for (uint32_t i = 0; i < size; i++) {
                    acc = static_cast<uint8_t>(acc + rd8(src + i));
                    out.push_back(acc);
                }
            }
            store(bus, dst, out, n != 0x16);
            return true;
        }
        case 0x19:  // SoundBiasChange: no sound hardware yet
            return true;
        default:
            last_unimpl_swi = static_cast<int>(n);  // surfaced in the app's status line
            return true;
    }
}

}  // namespace gba
