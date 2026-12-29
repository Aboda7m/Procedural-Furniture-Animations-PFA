// Keys.h
// Key names for the INI: "F7", "]", "Num5", "Insert" or a DirectX scan code (65 or 0x41; 0 = no key). A name is a place on the
// keyboard, that of a US keyboard, whatever is printed there on another layout. No game types.
#pragma once

#include <string>
#include <string_view>

namespace PFA::Core
{
    // The scan code of a key as written in the INI; -1: not a key.
    [[nodiscard]] int KeyCode(std::string_view a_text);
    // "F7 (65)"; "none" for 0.
    [[nodiscard]] std::string KeyName(int a_code);
}
