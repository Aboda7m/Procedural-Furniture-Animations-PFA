// Ini.h
// The INI kept up to date: this version's file (the template, with its comments) with the user's values in it. No game types.
#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace PFA::Core
{
    struct IniMerge
    {
        std::map<std::string, std::string> values;    // by name in lower case: the user's where it is good, else the template's
        std::vector<std::string>           added;     // settings the file did not have
        std::vector<std::string>           fixed;     // "name = 'what it said' -> what it is now"
        std::vector<std::string>           unknown;   // settings this version does not know; kept in the file, under [Unknown]
        std::string                        text;      // the whole file as it should be
        // Only then is the file written again: one that is whole is left alone, with whatever the user wrote beside it.
        [[nodiscard]] bool Changed() const { return !added.empty() || !fixed.empty(); }
    };
    // What kind of value a setting takes goes by its name: b... true or false, f... a number, i...Key a key (core/Keys),
    // i... a whole number, s... anything.
    [[nodiscard]] IniMerge MergeIni(std::string_view a_template, std::string_view a_file);
}
