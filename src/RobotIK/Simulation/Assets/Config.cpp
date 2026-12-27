// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Assets/Config.hpp"
#include "RobotIK/Common/Text.hpp"

#include "BlackThorn/Builder/Yaml.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <span>

namespace robotik
{

// -----------------------------------------------------------------------------
//! Copies a YAML node into the config tree the scenario keeps.
static ConfigNode copy(bt::YamlNode const& p_node)
{
    ConfigNode result;
    if (!p_node.valid())
    {
        return result;
    }
    if (p_node.isMap())
    {
        // An empty map stays a null node: both mean "nothing declared".
        p_node.forEachMap(
            [&result](std::string_view p_key, bt::YamlNode p_value)
            { result.put(std::string(p_key), copy(p_value)); });
        return result;
    }
    if (p_node.isSeq())
    {
        p_node.forEachSeq([&result](bt::YamlNode p_item)
                          { result.push(copy(p_item)); });
        return result;
    }
    // A YAML null ("~" or nothing) stays a null node.
    std::string text = p_node.scalar();
    if ((text.empty() || text == "~" || text == "null") &&
        !p_node.isQuotedScalar())
    {
        return result;
    }
    return ConfigNode(std::move(text));
}

// -----------------------------------------------------------------------------
//! Empty node returned when a queried key is missing.
static ConfigNode const& nullNode()
{
    static ConfigNode const empty;
    return empty;
}

// -----------------------------------------------------------------------------
//! Parses a sequence index, or nothing when the text is not one.
static std::optional<std::size_t> index(std::string_view p_text)
{
    std::size_t value = 0;
    auto const [end, error] =
        std::from_chars(p_text.data(), p_text.data() + p_text.size(), value);
    if (error != std::errc{} || end != p_text.data() + p_text.size())
    {
        return std::nullopt;
    }
    return value;
}

// -----------------------------------------------------------------------------
Result<ConfigNode> ConfigNode::load(std::filesystem::path const& p_path)
{
    auto parsed = bt::YamlDocument::parseFile(p_path.string());
    if (!parsed)
    {
        return failure("Cannot read '" + p_path.string() + "': " + parsed.getError());
    }
    return copy(parsed.getValue().root());
}

// -----------------------------------------------------------------------------
Result<ConfigNode> ConfigNode::parse(std::string const& p_text)
{
    auto parsed = bt::YamlDocument::parseText(p_text);
    if (!parsed)
    {
        return failure("Invalid YAML: " + parsed.getError());
    }
    return copy(parsed.getValue().root());
}

// -----------------------------------------------------------------------------
Result<ConfigNode> ConfigNode::loadSection(std::filesystem::path const& p_path,
                                           std::string const& p_section)
{
    ROBOTIK_TRY_LET(file, load(p_path));
    ROBOTIK_TRY(file.read(p_path.string(), { p_section.c_str() }));
    if (!file.at(p_section).isMap())
    {
        return failure(p_path.string() + ": no '" + p_section + ":' section");
    }
    return file.at(p_section);
}

// -----------------------------------------------------------------------------
bool ConfigNode::has(std::string_view p_key) const
{
    return !at(p_key).isNull();
}

// -----------------------------------------------------------------------------
ConfigNode const& ConfigNode::at(std::string_view p_key) const
{
    for (auto const& [key, value] : m_entries)
    {
        if (key == p_key)
        {
            return value;
        }
    }
    return nullNode();
}

// -----------------------------------------------------------------------------
Result<void> ConfigNode::read(std::string_view p_where,
                              std::initializer_list<Key> p_keys) const
{
    for (auto const& [key, value] : m_entries)
    {
        if (std::ranges::find(p_keys, key, &Key::m_name) != p_keys.end())
        {
            continue;
        }
        std::vector<std::string_view> names;
        for (Key const& known : p_keys)
        {
            names.push_back(known.m_name);
        }
        std::string const closest = closestWord(key, names);
        return within(
            p_where,
            Result<void>(failure(
                "unknown key '" + key + "'" +
                (closest.empty() ? " (known keys: " + joined(names, " ") + ")"
                                 : " (did you mean '" + closest + "'?)"))));
    }
    for (Key const& key : p_keys)
    {
        ROBOTIK_TRY(within(p_where, get(key)));
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> ConfigNode::get(Key const& p_key) const
{
    return p_key.m_read && has(p_key.m_name) ? p_key.m_read(*this, p_key.m_name)
                                             : success();
}

// -----------------------------------------------------------------------------
Failure ConfigNode::Key::notOneOf(std::vector<std::string_view> const& p_words,
                                  std::string_view p_key,
                                  std::string const& p_text)
{
    return failure(std::string(p_key) + " must be " + choiceOf(p_words) +
                   ", not '" + p_text + "'");
}

// -----------------------------------------------------------------------------
Result<void> ConfigNode::store(
    std::string_view p_key,
    std::map<std::string, std::string, std::less<>>& p_values) const
{
    if (!at(p_key).isMap())
    {
        return failure("'" + std::string(p_key) + "' must be a map of texts");
    }
    for (auto const& [name, value] : at(p_key).entries())
    {
        if (!value.isScalar())
        {
            return failure(std::string(p_key) + "." + name +
                           " must be a text or a number");
        }
        p_values[name] = value.scalar();
    }
    return success();
}

// -----------------------------------------------------------------------------
ConfigNode const& ConfigNode::item(std::string_view p_id) const
{
    for (ConfigNode const& item : m_items)
    {
        if (item.isMap() && item.at("id").scalar() == p_id)
        {
            return item;
        }
    }
    if (std::optional<std::size_t> const position = index(p_id);
        position && *position < m_items.size())
    {
        return m_items[*position];
    }
    return nullNode();
}

// -----------------------------------------------------------------------------
std::string ConfigNode::text(std::string_view p_key,
                             std::string_view p_default) const
{
    ConfigNode const& value = at(p_key);
    return value.isScalar() ? value.scalar() : std::string(p_default);
}

// -----------------------------------------------------------------------------
std::optional<double> ConfigNode::asNumber() const
{
    if (!isScalar())
    {
        return std::nullopt;
    }
    double value = 0.0;
    char const* const begin = m_scalar.data();
    char const* const end = begin + m_scalar.size();
    char const* const start =
        (begin != end && *begin == '+') ? begin + 1 : begin;
    auto const [last, error] = std::from_chars(start, end, value);
    if (error != std::errc{} || last != end)
    {
        return std::nullopt;
    }
    return value;
}

// -----------------------------------------------------------------------------
Result<double> ConfigNode::number(std::string_view p_key,
                                  double p_default) const
{
    ConfigNode const& value = at(p_key);
    if (value.isNull())
    {
        return p_default;
    }
    std::optional<double> const parsed = value.asNumber();
    if (!parsed)
    {
        return failure("'" + std::string(p_key) + "' is not a number: '" +
                       value.scalar() + "'");
    }
    return *parsed;
}

// -----------------------------------------------------------------------------
Result<std::uint32_t> ConfigNode::count(std::string_view p_key,
                                        std::uint32_t p_default) const
{
    ConfigNode const& value = at(p_key);
    if (value.isNull())
    {
        return p_default;
    }
    std::optional<double> const parsed = value.asNumber();
    if (!parsed || *parsed < 0.0 || *parsed != std::floor(*parsed) ||
        *parsed > static_cast<double>(std::numeric_limits<std::uint32_t>::max()))
    {
        return failure("'" + std::string(p_key) +
                       "' is not a whole number (0, 1, 2...): '" +
                       value.scalar() + "'");
    }
    return static_cast<std::uint32_t>(*parsed);
}

// -----------------------------------------------------------------------------
Result<bool> ConfigNode::flag(std::string_view p_key, bool p_default) const
{
    ConfigNode const& value = at(p_key);
    if (value.isNull())
    {
        return p_default;
    }
    std::string const& text = value.scalar();
    if (text == "true" || text == "yes" || text == "on" || text == "1")
    {
        return true;
    }
    if (text == "false" || text == "no" || text == "off" || text == "0")
    {
        return false;
    }
    return failure("'" + std::string(p_key) + "' is not a boolean: '" + text +
                   "'");
}

// -----------------------------------------------------------------------------
Result<Vector3> ConfigNode::vector3(std::string_view p_key,
                                    Vector3 p_default) const
{
    ConfigNode const& value = at(p_key);
    if (value.isNull())
    {
        return p_default;
    }
    std::optional<double> x;
    std::optional<double> y;
    std::optional<double> z;
    if (value.isSequence() && value.items().size() == 3U)
    {
        x = value.items()[0].asNumber();
        y = value.items()[1].asNumber();
        z = value.items()[2].asNumber();
    }
    if (!x || !y || !z)
    {
        return failure("'" + std::string(p_key) + "' must be [x, y, z]");
    }
    return Vector3{ *x, *y, *z };
}

// -----------------------------------------------------------------------------
Result<std::array<double, 2>> ConfigNode::range(std::string_view p_key) const
{
    ConfigNode const& value = at(p_key);
    if (value.isNull())
    {
        return std::array<double, 2>{ 0.0, 0.0 };
    }
    std::optional<double> low;
    std::optional<double> high;
    if (value.isSequence() && value.items().size() == 2U)
    {
        low = value.items()[0].asNumber();
        high = value.items()[1].asNumber();
    }
    if (!low || !high || *high < *low)
    {
        return failure("'" + std::string(p_key) + "' must be [min, max]");
    }
    return std::array<double, 2>{ *low, *high };
}

// -----------------------------------------------------------------------------
std::vector<std::string> ConfigNode::strings(std::string_view p_key) const
{
    ConfigNode const& value = at(p_key);
    std::vector<std::string> result;
    if (value.isSequence())
    {
        for (ConfigNode const& item : value.items())
        {
            result.push_back(item.scalar());
        }
    }
    else if (value.isScalar())
    {
        result.push_back(value.scalar());
    }
    return result;
}

// -----------------------------------------------------------------------------
Result<Pose> ConfigNode::pose(std::string_view p_key) const
{
    ConfigNode const& value = at(p_key);
    if (!value.isNull() && !value.isMap())
    {
        return failure("'" + std::string(p_key) +
                       "' must be { position, rpy | quaternion }");
    }
    ROBOTIK_TRY(value.read(p_key, { "position", "rpy", "quaternion" }));
    return value.asPose();
}

// -----------------------------------------------------------------------------
Result<Pose> ConfigNode::asPose() const
{
    Pose pose{ Vector3::ZERO, Quaternion{} };
    if (!isMap())
    {
        return pose;
    }
    ROBOTIK_TRY_ASSIGN(pose.position, vector3("position", Vector3::ZERO));
    ConfigNode const& quaternion = at("quaternion");
    if (!quaternion.isNull())
    {
        std::array<std::optional<double>, 4> q;
        if (quaternion.isSequence() && quaternion.items().size() == 4U)
        {
            for (std::size_t i = 0; i < 4U; ++i)
            {
                q[i] = quaternion.items()[i].asNumber();
            }
        }
        if (std::ranges::any_of(q, [](auto const& p_v) noexcept { return !p_v; }))
        {
            return failure("'quaternion' must be [w, x, y, z]");
        }
        pose.rotation = Quaternion(*q[0], *q[1], *q[2], *q[3]).normalized();
        return pose;
    }
    Vector3 angles = Vector3::ZERO;
    ROBOTIK_TRY_ASSIGN(angles, vector3("rpy", Vector3::ZERO));
    pose.rotation =
        Quaternion::fromRpy(Radians(angles.x), Radians(angles.y), Radians(angles.z));
    return pose;
}

// -----------------------------------------------------------------------------
ConfigNode* ConfigNode::child(std::string_view p_segment)
{
    if (m_kind == Kind::Map || m_kind == Kind::Null)
    {
        for (auto& [key, value] : m_entries)
        {
            if (key == p_segment)
            {
                return &value;
            }
        }
        put(std::string(p_segment), ConfigNode());
        return &m_entries.back().second;
    }
    if (m_kind == Kind::Sequence)
    {
        for (ConfigNode& item : m_items)
        {
            if (item.isMap() && item.at("id").scalar() == p_segment)
            {
                return &item;
            }
        }
        if (std::optional<std::size_t> const position = index(p_segment);
            position && *position < m_items.size())
        {
            return &m_items[*position];
        }
    }
    return nullptr;
}

// -----------------------------------------------------------------------------
Result<void> ConfigNode::set(std::string_view p_path, ConfigNode p_value)
{
    ConfigNode* node = this;
    std::string_view rest = p_path;
    while (!rest.empty())
    {
        std::size_t const dot = rest.find('.');
        std::string_view const segment = rest.substr(0, dot);
        ConfigNode* const next = node->child(segment);
        if (next == nullptr)
        {
            return failure("Override '" + std::string(p_path) + "': no '" +
                           std::string(segment) + "' here");
        }
        node = next;
        rest = dot == std::string_view::npos ? std::string_view{}
                                             : rest.substr(dot + 1U);
    }
    *node = std::move(p_value);
    return success();
}

// -----------------------------------------------------------------------------
void ConfigNode::push(ConfigNode p_value)
{
    m_kind = Kind::Sequence;
    m_items.push_back(std::move(p_value));
}

// -----------------------------------------------------------------------------
void ConfigNode::put(std::string p_key, ConfigNode p_value)
{
    m_kind = Kind::Map;
    for (auto& [key, value] : m_entries)
    {
        if (key == p_key)
        {
            value = std::move(p_value);
            return;
        }
    }
    m_entries.emplace_back(std::move(p_key), std::move(p_value));
}

// -----------------------------------------------------------------------------
Result<ConfigNode> substitute(
    ConfigNode const& p_node,
    std::function<Result<std::optional<ConfigNode>>(std::string_view)> const&
        p_lookup)
{
    if (p_node.isMap())
    {
        ConfigNode copy;
        for (auto const& [key, value] : p_node.entries())
        {
            // A key may name a value too: tells: { "${slot}": ... }.
            ROBOTIK_TRY_LET(name, substitute(ConfigNode(key), p_lookup));
            if (!name.isScalar())
            {
                return failure("the key '" + key +
                               "' must stay a text or a number");
            }
            ROBOTIK_TRY_LET(inner, substitute(value, p_lookup));
            copy.put(name.scalar(), std::move(inner));
        }
        return copy;
    }
    if (p_node.isSequence())
    {
        ConfigNode copy;
        for (ConfigNode const& item : p_node.items())
        {
            ROBOTIK_TRY_LET(inner, substitute(item, p_lookup));
            copy.push(std::move(inner));
        }
        return copy;
    }
    if (!p_node.isScalar() || p_node.scalar().find("${") == std::string::npos)
    {
        return p_node;
    }
    std::string text = p_node.scalar();
    std::string result;
    std::size_t at = 0U;
    while (at < text.size())
    {
        std::size_t const first = text.find("${", at);
        if (first == std::string::npos)
        {
            result += text.substr(at);
            break;
        }
        std::size_t const close = text.find('}', first);
        if (close == std::string::npos)
        {
            return failure("'${' without '}' in '" + text + "'");
        }
        // The innermost name first: ${knows.${slot}}.
        std::size_t const open = text.rfind("${", close);
        std::string const name = text.substr(open + 2U, close - open - 2U);
        ROBOTIK_TRY_LET(value, p_lookup(name));
        if (!value)
        {
            // Not ours: kept for another reader.
            result += text.substr(at, close + 1U - at);
            at = close + 1U;
            continue;
        }
        if (open != first)
        {
            // A name inside a name: replace it in the text, and read the
            // outer name again.
            if (!value->isScalar())
            {
                return failure("'${" + name +
                               "}' is inside a name: its value must be a "
                               "text or a number");
            }
            text = text.substr(0U, open) + value->scalar() +
                   text.substr(close + 1U);
            continue;
        }
        if (open == 0U && close + 1U == text.size())
        {
            return *value; // the whole value, of any shape
        }
        if (!value->isScalar())
        {
            return failure("'${" + name +
                           "}' is inside a text: its value must be a text "
                           "or a number");
        }
        result += text.substr(at, open - at) + value->scalar();
        at = close + 1U;
    }
    return ConfigNode(result);
}

// -----------------------------------------------------------------------------
Result<std::vector<ConfigNode>> expandForEach(ConfigNode const& p_entry)
{
    if (!p_entry.isMap() || !p_entry.has("for_each"))
    {
        return std::vector<ConfigNode>{ p_entry };
    }
    ConfigNode const& names = p_entry.at("for_each");
    if (!names.isMap() || names.entries().empty())
    {
        return failure("for_each takes a map: { name: [values] }");
    }
    ConfigNode body;
    for (auto const& [key, value] : p_entry.entries())
    {
        if (key != "for_each")
        {
            body.put(key, value);
        }
    }
    // One map of values per combination, the last name changing first.
    std::vector<std::map<std::string, ConfigNode, std::less<>>> combinations(
        1U);
    for (auto const& [name, values] : names.entries())
    {
        if (!values.isSequence() || values.items().empty())
        {
            return failure("for_each." + name + " takes a list of values");
        }
        std::vector<std::map<std::string, ConfigNode, std::less<>>> next;
        for (auto const& combination : combinations)
        {
            for (ConfigNode const& value : values.items())
            {
                auto more = combination;
                more.emplace(name, value);
                next.push_back(std::move(more));
            }
        }
        combinations = std::move(next);
    }
    std::vector<ConfigNode> entries;
    for (auto const& combination : combinations)
    {
        ConfigNode entry;
        ROBOTIK_TRY_ASSIGN(
            entry,
            substitute(body,
                       [&combination](std::string_view p_name)
                           -> Result<std::optional<ConfigNode>>
                       {
                           auto const found = combination.find(p_name);
                           if (found == combination.end())
                           {
                               return std::optional<ConfigNode>();
                           }
                           return std::optional<ConfigNode>(found->second);
                       }));
        entries.push_back(std::move(entry));
    }
    return entries;
}

} // namespace robotik
