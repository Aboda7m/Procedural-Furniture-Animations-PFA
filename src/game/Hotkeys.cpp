#include "game/Hotkeys.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <utility>

namespace PFA::Game::Hotkeys
{
    namespace
    {
        struct Binding
        {
            std::uint32_t         scanCode = 0;
            std::function<void()> down, up;
        };
        // Append only: an entry is complete before s_count includes it and is not changed afterwards, so no lock is needed.
        std::array<Binding, 24>  s_bindings;
        std::atomic<std::size_t> s_count{ 0 };

        class Listener final : public RE::BSTEventSink<RE::InputEvent*>
        {
            RE::BSEventNotifyControl ProcessEvent(RE::InputEvent* const* a_first, RE::BSTEventSource<RE::InputEvent*>*) override
            {
                const auto count = s_count.load(std::memory_order_acquire);
                for (const auto* event = a_first ? *a_first : nullptr; event; event = event->next) {
                    const auto* button = event->GetDevice() == RE::INPUT_DEVICE::kKeyboard ? event->AsButtonEvent() : nullptr;
                    if (!button || !(button->IsDown() || button->IsUp())) {
                        continue;
                    }
                    for (std::size_t i = 0; i < count; ++i) {
                        const auto& b      = s_bindings[i];
                        const auto& action = button->IsDown() ? b.down : b.up;
                        if (b.scanCode == button->GetIDCode() && action) {
                            action();
                        }
                    }
                }
                return RE::BSEventNotifyControl::kContinue;
            }
        };
    }

    void Install()
    {
        if (auto* input = RE::BSInputDeviceManager::GetSingleton()) {
            static Listener listener;
            input->AddEventSink(&listener);   // (the game keeps the pointer; the same listener is never added twice)
        } else {
            logger::error("[Hotkeys] no input device manager: the plugin's keys do not work in this session.");
        }
    }

    void Bind(std::uint32_t a_scanCode, std::function<void()> a_down, std::function<void()> a_up)
    {
        const auto index = s_count.load(std::memory_order_relaxed);
        if (!a_scanCode) {
            return;
        }
        if (index >= s_bindings.size()) {
            logger::error("[Hotkeys] no room for key 0x{:X}.", a_scanCode);
            return;
        }
        s_bindings[index] = { a_scanCode, std::move(a_down), std::move(a_up) };
        s_count.store(index + 1, std::memory_order_release);
    }
}
