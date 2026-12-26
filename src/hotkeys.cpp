#include "hotkeys.h"

#include <format>
#include <stdexcept>
#include <utility>

#include <toml++/toml.hpp>

namespace aliengo {

namespace {

std::optional<ftxui::Event> parse_key(const std::string &name) {
    using ftxui::Event;
    if (name.size() == 1) {
        return Event::Character(name);
    }
    static const std::vector<std::pair<std::string_view, Event>> kNamed = {
        {"Space", Event::Character(' ')},
        {"Enter", Event::Return},
        {"Escape", Event::Escape},
        {"Tab", Event::Tab},
        {"Backspace", Event::Backspace},
        {"ArrowUp", Event::ArrowUp},
        {"ArrowDown", Event::ArrowDown},
        {"ArrowLeft", Event::ArrowLeft},
        {"ArrowRight", Event::ArrowRight},
        {"PageUp", Event::PageUp},
        {"PageDown", Event::PageDown},
        {"Home", Event::Home},
        {"End", Event::End},
        {"F1", Event::F1},
        {"F2", Event::F2},
        {"F3", Event::F3},
        {"F4", Event::F4},
        {"F5", Event::F5},
        {"F6", Event::F6},
        {"F7", Event::F7},
        {"F8", Event::F8},
        {"F9", Event::F9},
        {"F10", Event::F10},
        {"F11", Event::F11},
        {"F12", Event::F12},
    };
    for (const auto &[key, event] : kNamed) {
        if (key == name) {
            return event;
        }
    }
    return std::nullopt;
}

} // namespace

Hotkeys Hotkeys::load(const std::filesystem::path &path) {
    const std::string file = path.string();
    toml::table root;
    try {
        root = toml::parse_file(file);
    } catch (const toml::parse_error &error) {
        throw std::runtime_error(std::format("{}: {}", file, error.description()));
    }
    const toml::table *table = root.get_as<toml::table>("hotkeys");
    if (table == nullptr) {
        throw std::runtime_error(file + ": missing section [hotkeys]");
    }
    Hotkeys hotkeys;
    for (const ActionInfo &info : kActions) {
        std::vector<std::string> names;
        const toml::node *node = table->get(info.key);
        if (node == nullptr) {
            throw std::runtime_error(std::format("{} [hotkeys]: missing '{}'", file, info.key));
        }
        if (auto name = node->value<std::string>()) {
            names.push_back(*name);
        } else if (const toml::array *array = node->as_array()) {
            for (const toml::node &item : *array) {
                if (auto item_name = item.value<std::string>()) {
                    names.push_back(*item_name);
                } else {
                    throw std::runtime_error(std::format("{} [hotkeys]: '{}' must hold strings", file, info.key));
                }
            }
        }
        if (names.empty()) {
            throw std::runtime_error(std::format("{} [hotkeys]: '{}' needs a key or a list of keys", file, info.key));
        }
        for (const std::string &name : names) {
            const std::optional<ftxui::Event> event = parse_key(name);
            if (!event) {
                throw std::runtime_error(std::format("{} [hotkeys]: unknown key '{}' for '{}'", file, name, info.key));
            }
            if (hotkeys.lookup(*event)) {
                throw std::runtime_error(std::format("{} [hotkeys]: key '{}' is bound twice", file, name));
            }
            hotkeys.bindings_.push_back({*event, name, info.action});
        }
    }
    return hotkeys;
}

std::optional<Action> Hotkeys::lookup(const ftxui::Event &event) const {
    for (const Binding &binding : bindings_) {
        if (binding.event == event) {
            return binding.action;
        }
    }
    return std::nullopt;
}

std::string Hotkeys::keys(Action action) const {
    std::string out;
    for (const Binding &binding : bindings_) {
        if (binding.action == action) {
            out += (out.empty() ? "" : "/") + binding.name;
        }
    }
    return out;
}

} // namespace aliengo
