#include <jni.h>

#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "bus.hpp"
#include "cpu.hpp"

namespace {
constexpr int W = 240, H = 160;
constexpr uint64_t CYCLES_PER_FRAME = 280896;  // 228 lines * 1232 cycles

std::unique_ptr<gba::Bus> g_bus;
std::unique_ptr<gba::ARM7TDMI> g_cpu;
}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_pixelpoint_Native_loadRom(JNIEnv* env, jclass, jbyteArray data) {
    jsize n = env->GetArrayLength(data);
    std::vector<uint8_t> rom(static_cast<size_t>(n));
    env->GetByteArrayRegion(data, 0, n, reinterpret_cast<jbyte*>(rom.data()));

    auto bus = std::make_unique<gba::Bus>();
    std::string err;
    if (!bus->cart.load(rom, &err)) return env->NewStringUTF(("ERROR: " + err).c_str());
    g_bus = std::move(bus);
    g_cpu = std::make_unique<gba::ARM7TDMI>(*g_bus);
    g_cpu->reset(true);

    char buf[256];
    std::snprintf(buf, sizeof buf, "%s (%s) - %zu KB - save: %s - header %s", g_bus->cart.title.c_str(),
                  g_bus->cart.game_code.c_str(), g_bus->cart.rom.size() / 1024,
                  gba::Cartridge::save_name(g_bus->cart.save), g_bus->cart.header_ok ? "OK" : "BAD");
    return env->NewStringUTF(buf);
}

JNIEXPORT void JNICALL Java_com_pixelpoint_Native_runFrame(JNIEnv* env, jclass, jintArray out) {
    if (g_cpu) {
        uint64_t target = g_cpu->total_cycles + CYCLES_PER_FRAME;
        while (g_cpu->total_cycles < target) g_bus->tick(g_cpu->step());
    }
    // TODO(step 4): the PPU renders here. Until then the screen is black.
    std::vector<jint> black(W * H, static_cast<jint>(0xFF000000));
    env->SetIntArrayRegion(out, 0, W * H, black.data());
}

JNIEXPORT void JNICALL Java_com_pixelpoint_Native_setKeys(JNIEnv*, jclass, jint mask) {
    if (g_bus) g_bus->set_keys(static_cast<uint16_t>(mask));
}

JNIEXPORT jstring JNICALL Java_com_pixelpoint_Native_status(JNIEnv* env, jclass) {
    if (!g_cpu) return env->NewStringUTF("No ROM loaded");
    char buf[1100];
    int n = std::snprintf(buf, sizeof buf, "PC=%08X  %s  mode=%02X  line=%u  cycles=%llu", g_cpu->pc_next(),
                          g_cpu->thumb ? "Thumb" : "ARM", g_cpu->mode, g_bus->vcount,
                          static_cast<unsigned long long>(g_cpu->total_cycles));
    if (g_cpu->undef_count) {
        n += std::snprintf(buf + n, sizeof buf - n, "\nUNDEFINED x%u at %08X, opcode %08X, cpsr %08X",
                           g_cpu->undef_count, g_cpu->undef_pc, g_cpu->undef_op, g_cpu->undef_cpsr);
        n += std::snprintf(buf + n, sizeof buf - n, "\nr0-3 %08X %08X %08X %08X  sp %08X lr %08X",
                           g_cpu->undef_regs[0], g_cpu->undef_regs[1], g_cpu->undef_regs[2], g_cpu->undef_regs[3],
                           g_cpu->undef_regs[13], g_cpu->undef_regs[14]);
        n += std::snprintf(buf + n, sizeof buf - n, "\nLast instructions (oldest first):");
        uint32_t total = g_cpu->trace_n < 8 ? g_cpu->trace_n : 8;
        for (uint32_t k = g_cpu->trace_n - total; k < g_cpu->trace_n; k++)
            n += std::snprintf(buf + n, sizeof buf - n, "\n  %08X: %08X", g_cpu->trace_pc[k & 15], g_cpu->trace_op[k & 15]);
    }
    if (g_cpu->last_unimpl_swi >= 0)
        std::snprintf(buf + n, sizeof buf - n, "\nBIOS call 0x%02X not implemented yet", g_cpu->last_unimpl_swi);
    return env->NewStringUTF(buf);
}

}  // extern "C"
