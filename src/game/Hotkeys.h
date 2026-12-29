// Hotkeys.h
// A keyboard key by its DirectX scan code: an action when it goes down (once, not again while it is held), another when it comes up.
#pragma once

#include <cstdint>
#include <functional>

namespace PFA::Game::Hotkeys
{
    void Install();   // kDataLoaded: starts listening. Never keeps a key from the game or from other mods
    // kDataLoaded only, always on that same thread. a_scanCode 0: nothing is bound. One key can have several actions. They run inside
    // the game's input dispatch: set an atomic or queue a task there, nothing more.
    void Bind(std::uint32_t a_scanCode, std::function<void()> a_down, std::function<void()> a_up = {});
}
