#include "core/Framework.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace PFA::Core
{
    namespace
    {
        std::string Trim(std::string_view s)
        {
            const auto b = s.find_first_not_of(" \t\r\n"), e = s.find_last_not_of(" \t\r\n");
            return b == std::string_view::npos ? std::string() : std::string(s.substr(b, e - b + 1));
        }
        std::vector<std::string> List(std::string_view s)
        {
            std::vector<std::string> out;
            while (!s.empty()) {
                const auto comma = s.find(',');
                if (auto one = Trim(s.substr(0, comma)); !one.empty()) {
                    out.push_back(std::move(one));
                }
                s = comma == std::string_view::npos ? std::string_view{} : s.substr(comma + 1);
            }
            return out;
        }
    }

    Framework ParseFramework(std::string_view a_text)
    {
        Framework f;
        while (!a_text.empty()) {
            const auto end  = a_text.find('\n');
            const auto line = Trim(a_text.substr(0, end));
            a_text          = end == std::string_view::npos ? std::string_view{} : a_text.substr(end + 1);
            const auto eq   = line.find('=');
            if (line.empty() || line[0] == ';' || line[0] == '#' || line[0] == '[' || eq == std::string::npos) {
                continue;
            }
            auto key = Trim(std::string_view(line).substr(0, eq));
            std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            const auto value = Trim(std::string_view(line).substr(eq + 1));
            if (value.empty() || value[0] == '<') {   // (a placeholder of the example file)
                continue;
            }
            if (key == "splugin") {
                f.plugin = value;
            } else if (key == "ifaction") {
                f.faction = static_cast<std::uint32_t>(std::strtoul(value.c_str(), nullptr, 0));
            } else if (key == "sscripts") {
                f.scripts = List(value);
            } else if (key == "scentrealias") {
                f.centreAlias = value;
            } else if (key == "scentrefunction") {
                f.centreFunction = value;
            } else if (key == "slibrary") {
                f.joinLibrary = value;
            } else if (key == "sentry") {
                f.joinExport = value;
            } else if (key == "ssoft") {
                f.softBones = List(value);
            } else if (key == "schest") {
                f.chestBones = List(value);
            }
        }
        return f;
    }
}
