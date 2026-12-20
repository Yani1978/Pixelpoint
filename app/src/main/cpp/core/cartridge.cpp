#include "cartridge.hpp"

#include <algorithm>
#include <cstring>

namespace gba {

static bool contains(const std::vector<uint8_t>& rom, const char* s) {
    size_t n = std::strlen(s);
    return std::search(rom.begin(), rom.end(), s, s + n) != rom.end();
}

bool Cartridge::load(const std::vector<uint8_t>& data, std::string* err) {
    if (data.size() < 0xC0) {
        if (err) *err = "File too small to be a GBA ROM";
        return false;
    }
    if (data.size() > 32u * 1024 * 1024) {
        if (err) *err = "ROM larger than 32 MiB";
        return false;
    }
    rom = data;
    title.assign(reinterpret_cast<const char*>(&rom[0xA0]), 12);
    game_code.assign(reinterpret_cast<const char*>(&rom[0xAC]), 4);
    maker.assign(reinterpret_cast<const char*>(&rom[0xB0]), 2);
    while (!title.empty() && title.back() == '\0') title.pop_back();

    uint8_t chk = 0;
    for (int i = 0xA0; i <= 0xBC; i++) chk = static_cast<uint8_t>(chk - rom[i]);
    chk = static_cast<uint8_t>(chk - 0x19);
    header_ok = rom[0xB2] == 0x96 && chk == rom[0xBD];

    // Save type detection: the SDK library embeds an ID string in the ROM.
    if (contains(rom, "EEPROM_V")) save = SaveType::Eeprom;
    else if (contains(rom, "FLASH1M_V")) save = SaveType::Flash1M;
    else if (contains(rom, "FLASH512_V") || contains(rom, "FLASH_V")) save = SaveType::Flash512;
    else if (contains(rom, "SRAM_V") || contains(rom, "SRAM_F_V")) save = SaveType::Sram;
    else save = SaveType::None;
    return true;
}

const char* Cartridge::save_name(SaveType t) {
    switch (t) {
        case SaveType::Sram: return "SRAM";
        case SaveType::Flash512: return "Flash 64K";
        case SaveType::Flash1M: return "Flash 128K";
        case SaveType::Eeprom: return "EEPROM";
        default: return "None/unknown";
    }
}

}  // namespace gba
