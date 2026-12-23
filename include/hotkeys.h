#pragma once

#include <array>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <ftxui/component/event.hpp>

namespace aliengo {

enum class Action {
    TabChirp,
    TabStepThighCalf,
    TabStepHip,
    TabState,
    NextField,
    PrevField,
    Increase,
    Decrease,
    IncreaseCoarse,
    DecreaseCoarse,
    Invert,
    Start,
    Confirm,
    Abort,
    SaveConfig,
    ReloadConfig,
    Quit,
};

struct ActionInfo {
    Action action;
    std::string_view key; // in tui.toml [hotkeys]
    std::string_view help;
};

constexpr std::array<ActionInfo, 17> kActions = {{
    {Action::TabChirp, "tab_chirp", "chirp tab"},
    {Action::TabStepThighCalf, "tab_step_thigh_calf", "step_thigh_calf tab"},
    {Action::TabStepHip, "tab_step_hip", "step_hip tab"},
    {Action::TabState, "tab_state", "state tab"},
    {Action::NextField, "next_field", "next field"},
    {Action::PrevField, "prev_field", "previous field"},
    {Action::Increase, "increase", "increase"},
    {Action::Decrease, "decrease", "decrease"},
    {Action::IncreaseCoarse, "increase_coarse", "increase x10"},
    {Action::DecreaseCoarse, "decrease_coarse", "decrease x10"},
    {Action::Invert, "invert", "invert sign"},
    {Action::Start, "start", "start excitation"},
    {Action::Confirm, "confirm", "confirm start"},
    {Action::Abort, "abort", "abort"},
    {Action::SaveConfig, "save_config", "save config"},
    {Action::ReloadConfig, "reload_config", "reload config"},
    {Action::Quit, "quit", "quit"},
}};

// Hotkeys from tui.toml: [hotkeys] action = "key" or ["key", ...]. Keys are a single character (case-sensitive) or a
// name: Space, Enter, Escape, Tab, Backspace, ArrowUp, ArrowDown, ArrowLeft, ArrowRight, PageUp, PageDown, Home, End,
// F1..F12. Ctrl+C always quits and Ctrl+Z is ignored, so neither can be bound.
class Hotkeys {
  public:
    // Throws std::runtime_error on a missing action, an unknown key name or a key bound twice.
    static Hotkeys load(const std::filesystem::path &path);

    std::optional<Action> lookup(const ftxui::Event &event) const;
    // The keys of an action as written in the file, e.g. "j/ArrowDown".
    std::string keys(Action action) const;

  private:
    struct Binding {
        ftxui::Event event;
        std::string name;
        Action action;
    };
    std::vector<Binding> bindings_;
};

} // namespace aliengo
