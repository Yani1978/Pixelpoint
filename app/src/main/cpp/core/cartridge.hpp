#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace gba {

enum class SaveType { None, Sram, Flash512, Flash1M, Eeprom };

struct Cartridge {
    std::vector<uint8_t> rom;
    std::string title, game_code, maker;
    bool header_ok = false;  // fixed byte 0x96 and complement checksum both valid
    SaveType save = SaveType::None;

    bool load(const std::vector<uint8_t>& data, std::string* err = nullptr);
    static const char* save_name(SaveType t);
};

}  // namespace gba
