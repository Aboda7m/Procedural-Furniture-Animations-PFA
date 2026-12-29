#include "core/Keys.h"

#include <cctype>

namespace PFA::Core
{
    namespace
    {
        struct Key
        {
            const char* name;
            int         code;
        };
        // The first name of a code is the one the log uses. A plain number is a scan code, so the digit keys are Key1 to Key0.
        constexpr Key kKeys[] = {
            { "None", 0 }, { "Escape", 0x01 }, { "Esc", 0x01 }, { "Key1", 0x02 }, { "Key2", 0x03 }, { "Key3", 0x04 }, { "Key4", 0x05 }, { "Key5", 0x06 }, { "Key6", 0x07 }, { "Key7", 0x08 },
            { "Key8", 0x09 }, { "Key9", 0x0A }, { "Key0", 0x0B }, { "-", 0x0C }, { "Minus", 0x0C }, { "=", 0x0D }, { "Equals", 0x0D }, { "Backspace", 0x0E }, { "Tab", 0x0F },
            { "Q", 0x10 }, { "W", 0x11 }, { "E", 0x12 }, { "R", 0x13 }, { "T", 0x14 }, { "Y", 0x15 }, { "U", 0x16 }, { "I", 0x17 }, { "O", 0x18 }, { "P", 0x19 },
            { "[", 0x1A }, { "LeftBracket", 0x1A }, { "]", 0x1B }, { "RightBracket", 0x1B }, { "Enter", 0x1C }, { "LeftCtrl", 0x1D }, { "LCtrl", 0x1D },
            { "A", 0x1E }, { "S", 0x1F }, { "D", 0x20 }, { "F", 0x21 }, { "G", 0x22 }, { "H", 0x23 }, { "J", 0x24 }, { "K", 0x25 }, { "L", 0x26 },
            { "Semicolon", 0x27 }, { "'", 0x28 }, { "Apostrophe", 0x28 }, { "`", 0x29 }, { "Grave", 0x29 }, { "Tilde", 0x29 }, { "LeftShift", 0x2A }, { "LShift", 0x2A }, { "\\", 0x2B }, { "Backslash", 0x2B },
            { "Z", 0x2C }, { "X", 0x2D }, { "C", 0x2E }, { "V", 0x2F }, { "B", 0x30 }, { "N", 0x31 }, { "M", 0x32 }, { ",", 0x33 }, { "Comma", 0x33 }, { ".", 0x34 }, { "Period", 0x34 },
            { "/", 0x35 }, { "Slash", 0x35 }, { "RightShift", 0x36 }, { "RShift", 0x36 }, { "NumMultiply", 0x37 }, { "LeftAlt", 0x38 }, { "LAlt", 0x38 }, { "Space", 0x39 }, { "CapsLock", 0x3A },
            { "F1", 0x3B }, { "F2", 0x3C }, { "F3", 0x3D }, { "F4", 0x3E }, { "F5", 0x3F }, { "F6", 0x40 }, { "F7", 0x41 }, { "F8", 0x42 }, { "F9", 0x43 }, { "F10", 0x44 },
            { "NumLock", 0x45 }, { "ScrollLock", 0x46 }, { "Num7", 0x47 }, { "Num8", 0x48 }, { "Num9", 0x49 }, { "NumMinus", 0x4A }, { "Num4", 0x4B }, { "Num5", 0x4C }, { "Num6", 0x4D },
            { "NumPlus", 0x4E }, { "Num1", 0x4F }, { "Num2", 0x50 }, { "Num3", 0x51 }, { "Num0", 0x52 }, { "NumPeriod", 0x53 }, { "Oem102", 0x56 }, { "F11", 0x57 }, { "F12", 0x58 },
            { "NumEnter", 0x9C }, { "RightCtrl", 0x9D }, { "RCtrl", 0x9D }, { "NumDivide", 0xB5 }, { "PrintScreen", 0xB7 }, { "PrtSc", 0xB7 }, { "RightAlt", 0xB8 }, { "RAlt", 0xB8 }, { "Pause", 0xC5 }, { "Home", 0xC7 }, { "Up", 0xC8 },
            { "PageUp", 0xC9 }, { "Left", 0xCB }, { "Right", 0xCD }, { "End", 0xCF }, { "Down", 0xD0 }, { "PageDown", 0xD1 }, { "Insert", 0xD2 }, { "Delete", 0xD3 }, { "LeftWin", 0xDB }, { "RightWin", 0xDC }, { "Menu", 0xDD },
        };

        // letters and digits in lower case; spaces and underscores between them do not count ("Page Up", "page_up")
        std::string Plain(std::string_view a_text)
        {
            std::string out;
            for (const char c : a_text) {
                if (c != ' ' && c != '\t' && c != '_' && c != '"') {
                    out += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                }
            }
            return out;
        }
    }

    int KeyCode(std::string_view a_text)
    {
        const std::string text = Plain(a_text);
        for (const auto& key : kKeys) {
            if (text == Plain(key.name)) {
                return key.code;
            }
        }
        const bool        hex    = text.starts_with("0x");
        const std::string digits = hex ? text.substr(2) : text;
        if (digits.empty() || digits.size() > 6) {
            return -1;
        }
        int code = 0;
        for (const char c : digits) {
            const int d = c >= '0' && c <= '9' ? c - '0' : hex && c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
            if (d < 0) {
                return -1;
            }
            code = code * (hex ? 16 : 10) + d;
        }
        return code <= 0xFF ? code : -1;
    }

    std::string KeyName(int a_code)
    {
        if (a_code <= 0) {
            return "none";
        }
        const std::string number = std::to_string(a_code);   // (DirectX scan codes, in decimal)
        for (const auto& key : kKeys) {
            if (key.code == a_code) {
                return std::string(key.name) + " (" + number + ")";
            }
        }
        return number;
    }
}
