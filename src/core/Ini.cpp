#include "core/Ini.h"

#include "core/Keys.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <set>

namespace PFA::Core
{
    namespace
    {
        std::string Trim(std::string_view s)
        {
            const auto b = s.find_first_not_of(" \t\r\n");
            const auto e = s.find_last_not_of(" \t\r\n");
            return b == std::string_view::npos ? std::string() : std::string(s.substr(b, e - b + 1));
        }
        std::string Lower(std::string s)
        {
            std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return s;
        }
        // "name = value ; comment"
        bool Setting(std::string_view a_line, std::string& a_name, std::string& a_value)
        {
            const std::string line = Trim(a_line.substr(0, a_line.find(';')));
            const auto        eq   = line.find('=');
            if (line.empty() || line[0] == '[' || line[0] == '#' || eq == std::string::npos) {
                return false;
            }
            a_name  = Trim(std::string_view(line).substr(0, eq));
            a_value = Trim(std::string_view(line).substr(eq + 1));
            // (a file in another encoding, or no text at all, has no names in it)
            return !a_name.empty() && std::all_of(a_name.begin(), a_name.end(), [](unsigned char c) { return std::isalnum(c) || c == '_'; });
        }
        template <class F>
        void Lines(std::string_view a_text, F&& a_each)
        {
            while (!a_text.empty()) {
                const auto end = a_text.find('\n');
                auto       line = a_text.substr(0, end);
                if (!line.empty() && line.back() == '\r') {
                    line.remove_suffix(1);
                }
                a_each(line);
                a_text = end == std::string_view::npos ? std::string_view{} : a_text.substr(end + 1);
            }
        }
        // The value as it should be written; false: it is not one.
        bool Good(const std::string& a_name, const std::string& a_value, const std::string& a_default, std::string& a_out)
        {
            a_out = a_value;
            const char kind = a_name.empty() ? 's' : static_cast<char>(std::tolower(static_cast<unsigned char>(a_name[0])));
            if (kind == 's') {
                return true;
            }
            if (a_value.empty()) {
                return false;
            }
            const std::string low = Lower(a_value);
            if (kind == 'b') {
                const bool yes = low == "true" || low == "1" || low == "yes" || low == "on";
                a_out          = yes ? "true" : "false";
                return yes || low == "false" || low == "0" || low == "no" || low == "off";
            }
            if (kind == 'i' && Lower(a_name).ends_with("key")) {
                const int code = KeyCode(a_value);
                if (code == KeyCode(a_default)) {
                    a_out = a_default;   // (0x1B is written as the key it is)
                }
                return code >= 0;
            }
            std::replace(a_out.begin(), a_out.end(), ',', '.');   // 0,5
            char* end = nullptr;
            if (kind == 'i') {
                const long v = std::strtol(a_out.c_str(), &end, 0);
                return *end == 0 && v > -1000000 && v < 1000000;
            }
            const double v = std::strtod(a_out.c_str(), &end);
            return *end == 0 && std::isfinite(v) && std::fabs(v) < 1e6;
        }
    }

    IniMerge MergeIni(std::string_view a_template, std::string_view a_file)
    {
        IniMerge out;
        if (a_file.starts_with("\xEF\xBB\xBF")) {   // Notepad's mark at the start
            a_file.remove_prefix(3);
        }
        std::map<std::string, std::string> user;
        std::vector<std::string>           order;   // as the user wrote them
        std::string                        name, value;
        Lines(a_file, [&](std::string_view a_line) {
            if (Setting(a_line, name, value)) {
                if (!user.contains(Lower(name))) {
                    order.push_back(name);
                }
                user[Lower(name)] = value;   // (written twice: the last one counts)
            }
        });
        std::set<std::string> known;
        Lines(a_template, [&](std::string_view a_line) {
            if (!Setting(a_line, name, value)) {
                out.text += std::string(a_line) + "\n";
                return;
            }
            const std::string low = Lower(name), standard = value;
            known.insert(low);
            std::string now = standard;
            if (const auto it = user.find(low); it == user.end()) {
                out.added.push_back(name);
            } else if (!Good(name, it->second, standard, now)) {
                now = standard;
                out.fixed.push_back(name + " = '" + it->second + "' -> " + standard);
            }
            out.values[low] = now;
            out.text += name + " =" + (now.empty() ? "" : " " + now) + "\n";
        });
        for (const auto& n : order) {
            if (!known.contains(Lower(n))) {
                if (out.unknown.empty()) {
                    out.text += "\n[Unknown]\n; Settings this version does not know: a misspelt name, or one from another version. They do nothing.\n";
                }
                out.unknown.push_back(n);
                out.text += n + " = " + user[Lower(n)] + "\n";
            }
        }
        return out;
    }
}
