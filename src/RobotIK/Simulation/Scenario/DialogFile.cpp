// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Scenario/DialogFile.hpp"
#include "RobotIK/Common/Os.hpp"

#include "RobotIK/Common/File.hpp"
#include "RobotIK/Simulation/Scenario/PackagePath.hpp"

#include <cstdlib>

namespace robotik
{

//! End of the name of a model file.
static constexpr std::string_view LLM_SUFFIX = ".llm.yaml";

// -----------------------------------------------------------------------------
std::vector<std::filesystem::path> getLlmRoots()
{
    std::vector<std::filesystem::path> roots;
    if (char const* config = std::getenv("XDG_CONFIG_HOME");
        config != nullptr && *config != '\0')
    {
        roots.push_back(std::filesystem::path(config) / "robotik" / "llms");
    }
    else if (char const* home = std::getenv("HOME");
             home != nullptr && *home != '\0')
    {
        roots.push_back(std::filesystem::path(home) / ".config" / "robotik" /
                        "llms");
    }
    if (std::filesystem::path const exe = os::getExecutableDirectory();
        !exe.empty())
    {
        roots.push_back(exe.parent_path() / "share" / "robotik" / "llms");
        roots.push_back(exe.parent_path() / "data" / "llms");
    }
    std::erase_if(roots,
                  [](std::filesystem::path const& p_root)
                  { return !isDirectory(p_root); });
    return roots;
}

// -----------------------------------------------------------------------------
std::map<std::string, std::filesystem::path, std::less<>> findLlmFiles()
{
    std::map<std::string, std::filesystem::path, std::less<>> files;
    for (std::filesystem::path const& root : getLlmRoots())
    {
        std::error_code error;
        for (auto const& entry :
             std::filesystem::directory_iterator(root, error))
        {
            std::string const name = entry.path().filename().string();
            if (!entry.is_regular_file(error) || !name.ends_with(LLM_SUFFIX) ||
                name.size() == LLM_SUFFIX.size())
            {
                continue;
            }
            // emplace keeps the file of the first folder.
            files.emplace(name.substr(0U, name.size() - LLM_SUFFIX.size()),
                          entry.path());
        }
    }
    return files;
}

// -----------------------------------------------------------------------------
Result<LlmSpec> findLlm(std::string_view p_name)
{
    if (p_name.empty() || p_name == SCRIPTED_LLM)
    {
        return LlmSpec{};
    }
    auto const files = findLlmFiles();
    if (auto const found = files.find(p_name); found != files.end())
    {
        return readLlmFile(found->second);
    }
    std::string why = "dialog.model: no model '" + std::string(p_name) +
                      "' (" + std::string(p_name) + std::string(LLM_SUFFIX) +
                      ") in";
    for (std::filesystem::path const& root : getLlmRoots())
    {
        why += " " + root.string();
    }
    why += "; known: " + std::string(SCRIPTED_LLM);
    for (auto const& [name, file] : files)
    {
        why += ", " + name;
    }
    return failure(why);
}

// -----------------------------------------------------------------------------
Result<LlmSpec> readLlmFile(std::filesystem::path const& p_file)
{
    ConfigNode file;
    ROBOTIK_TRY_ASSIGN(file, ConfigNode::load(p_file));
    std::string const where = p_file.string();
    ROBOTIK_TRY(file.checkKeys({ "llm" }, where));
    if (!file.has("llm"))
    {
        return failure(where + ": no llm: section");
    }
    ConfigNode const& node = file.at("llm");
    ROBOTIK_TRY(node.checkKeys({ "provider",
                                 "url",
                                 "model",
                                 "api_key_env",
                                 "temperature",
                                 "max_tokens",
                                 "timeout",
                                 "warm_up",
                                 "record" },
                               where + ": llm"));
    LlmSpec spec;
    spec.file = p_file;
    spec.provider = node.text("provider", spec.provider);
    // Any name: the program says at the start of the mission whether it
    // offers it (addLanguageModelProvider), the file does not depend on it.
    if (spec.provider.empty())
    {
        return failure(where + ": llm.provider is empty (openai, anthropic, "
                               "scripted...)");
    }
    spec.url = node.text("url");
    spec.model = node.text("model");
    spec.api_key_env = node.text("api_key_env");
    if (node.has("temperature"))
    {
        double temperature = 0.0;
        ROBOTIK_TRY_ASSIGN(temperature, node.number("temperature", 0.0));
        spec.temperature = temperature;
    }
    Result<std::uint32_t> tokens = node.count("max_tokens", spec.max_tokens);
    if (!tokens)
    {
        return failure(where + ": llm." + tokens.error());
    }
    spec.max_tokens = tokens.value();
    ROBOTIK_TRY_ASSIGN(spec.timeout, node.quantity("timeout", spec.timeout));
    if (!(spec.timeout.value() > 0.0))
    {
        return failure(where + ": llm.timeout must be > 0");
    }
    Result<bool> warm_up = node.flag("warm_up", spec.warm_up);
    if (!warm_up)
    {
        return failure(where + ": llm." + warm_up.error());
    }
    spec.warm_up = warm_up.value();
    // A recording is written next to the file that asks for it.
    if (std::string const record = node.text("record"); !record.empty())
    {
        spec.record = p_file.parent_path() / record;
    }
    return spec;
}

// -----------------------------------------------------------------------------
Result<std::vector<ScriptedLanguageModel::Exchange>>
readDialogScript(std::filesystem::path const& p_file)
{
    ConfigNode file;
    ROBOTIK_TRY_ASSIGN(file, ConfigNode::load(p_file));
    std::string const where = p_file.string();
    ROBOTIK_TRY(file.checkKeys({ "exchanges" }, where));
    std::vector<ScriptedLanguageModel::Exchange> exchanges;
    for (ConfigNode const& item : file.at("exchanges").items())
    {
        ROBOTIK_TRY(item.checkKeys(
            { "heard", "call", "args", "say", "does_not_know" },
            where + ": exchanges"));
        ScriptedLanguageModel::Exchange exchange;
        exchange.heard = item.text("heard");
        if (exchange.heard.empty())
        {
            return failure(where + ": an exchange needs heard:");
        }
        exchange.call = item.text("call");
        for (auto const& [name, value] : item.at("args").entries())
        {
            if (!value.isScalar())
            {
                return failure(where + ": args." + name + " must be a value");
            }
            exchange.args[name] = value.scalar();
        }
        exchange.say = item.text("say");
        ROBOTIK_TRY_ASSIGN(exchange.does_not_know,
                           item.flag("does_not_know", false));
        exchanges.push_back(std::move(exchange));
    }
    return exchanges;
}

// -----------------------------------------------------------------------------
//! The keys of an older dialog: section, and what replaces each one.
static constexpr std::pair<std::string_view, std::string_view> OLD_KEYS[] = {
    { "tools", "every tool bound in C++ is offered: remove tools:" },
    { "goals",
      "the scenario logic offers its goals (PlanningDomain::offer): remove "
      "goals:, and give fixed values in defaults:" },
    { "role", "role: and language: are now one text, system:" },
    { "language", "role: and language: are now one text, system:" },
};

// -----------------------------------------------------------------------------
Result<DialogSpec> readDialog(std::filesystem::path const& p_root,
                              ConfigNode const& p_node)
{
    for (auto const& [key, why] : OLD_KEYS)
    {
        if (p_node.has(key))
        {
            return failure("dialog." + std::string(key) + ": " +
                           std::string(why));
        }
    }
    ROBOTIK_TRY(p_node.checkKeys({ "robot",
                                   "model",
                                   "system",
                                   "user",
                                   "defaults",
                                   "script",
                                   "narrate",
                                   "on_busy",
                                   "acknowledge" },
                                 "dialog"));
    DialogSpec spec;
    spec.robot = p_node.text("robot");
    spec.system = p_node.text("system");
    if (ConfigNode const& user = p_node.at("user");
        !user.isNull() && !user.isSequence())
    {
        return failure("dialog.user must be a list of sentences");
    }
    spec.user = p_node.strings("user");
    for (std::string const& sentence : spec.user)
    {
        if (sentence.empty())
        {
            return failure("dialog.user: a sentence is empty");
        }
    }
    ConfigNode const& defaults = p_node.at("defaults");
    if (!defaults.isNull() && !defaults.isMap())
    {
        return failure("dialog.defaults must map a tool to its values: "
                       "{ in: { bin: box } }");
    }
    for (auto const& [tool, values] : defaults.entries())
    {
        if (!values.isMap())
        {
            return failure("dialog.defaults." + tool +
                           " must map an argument to a value: { bin: box }");
        }
        for (auto const& [name, value] : values.entries())
        {
            if (!value.isScalar())
            {
                return failure("dialog.defaults." + tool + "." + name +
                               " must be a value");
            }
            spec.defaults[tool][name] = value.scalar();
        }
    }
    ROBOTIK_TRY_ASSIGN(spec.narrate, p_node.flag("narrate", spec.narrate));
    if (std::string const busy = p_node.text("on_busy", "refuse");
        busy == "replace")
    {
        spec.on_busy = DialogSpec::OnBusy::Replace;
    }
    else if (busy != "refuse")
    {
        return failure("dialog.on_busy must be refuse or replace, not '" +
                       busy + "'");
    }
    spec.acknowledge = p_node.text("acknowledge", spec.acknowledge);

    // The model by its name: it depends on the computer, not the package.
    ROBOTIK_TRY_ASSIGN(spec.llm, findLlm(p_node.text("model")));
    std::filesystem::path script;
    ROBOTIK_TRY_ASSIGN(script, packageFile(p_root, p_node.text("script")));
    if (!script.empty())
    {
        ROBOTIK_TRY_ASSIGN(spec.script, readDialogScript(script));
    }
    return spec;
}

} // namespace robotik
