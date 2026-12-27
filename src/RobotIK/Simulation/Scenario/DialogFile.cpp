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
    ROBOTIK_TRY_LET(node, ConfigNode::loadSection(p_file, "llm"));
    std::string const where = p_file.string() + ": llm";
    LlmSpec spec;
    spec.file = p_file;
    ROBOTIK_TRY(node.read(where,
                          { { "provider", spec.provider },
                            { "url", spec.url },
                            { "model", spec.model },
                            { "api_key_env", spec.api_key_env },
                            { "temperature", spec.temperature },
                            { "max_tokens", spec.max_tokens },
                            { "timeout", spec.timeout },
                            { "warm_up", spec.warm_up },
                            "record" }));
    // Any name: the program says at the start of the mission whether it
    // offers it (addLanguageModelProvider), the file does not depend on it.
    if (spec.provider.empty())
    {
        return failure(where + ".provider is empty (openai, anthropic, "
                               "scripted...)");
    }
    if (!(spec.timeout.value() > 0.0))
    {
        return failure(where + ".timeout must be > 0");
    }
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
    ROBOTIK_TRY_LET(file, ConfigNode::load(p_file));
    std::string const where = p_file.string();
    ROBOTIK_TRY(file.read(where, { "exchanges" }));
    return readEach(
        file.at("exchanges"),
        [&](ConfigNode const& p_node) -> Result<ScriptedLanguageModel::Exchange>
        {
            ScriptedLanguageModel::Exchange exchange;
            ROBOTIK_TRY(
                p_node.read(where + ": exchanges",
                            { { "heard", exchange.heard },
                              { "call", exchange.call },
                              { "args", exchange.args },
                              { "say", exchange.say },
                              { "does_not_know", exchange.does_not_know } }));
            if (exchange.heard.empty())
            {
                return failure(where + ": an exchange needs heard:");
            }
            return exchange;
        });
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
    if (ConfigNode const& user = p_node.at("user");
        !user.isNull() && !user.isSequence())
    {
        return failure("dialog.user must be a list of sentences");
    }
    DialogSpec spec;
    // The model by its name: it depends on the computer, not the package.
    ROBOTIK_TRY(p_node.read(
        "dialog",
        { { "robot", spec.robot },
          { "model",
            spec.llm,
            [](ConfigNode const& p_model)
            { return findLlm(p_model.scalar()); } },
          { "system", spec.system },
          { "user", spec.user },
          "defaults",
          { "script",
            spec.script,
            [&](ConfigNode const& p_script)
                -> Result<std::vector<ScriptedLanguageModel::Exchange>>
            {
                ROBOTIK_TRY_LET(file, packageFile(p_root, p_script.scalar()));
                return readDialogScript(file);
            } },
          { "narrate", spec.narrate },
          { "on_busy",
            spec.on_busy,
            { { "refuse", DialogSpec::OnBusy::Refuse },
              { "replace", DialogSpec::OnBusy::Replace } } },
          { "acknowledge", spec.acknowledge } }));
    if (std::ranges::find(spec.user, "") != spec.user.end())
    {
        return failure("dialog.user: a sentence is empty");
    }
    ConfigNode const& defaults = p_node.at("defaults");
    if (!defaults.isNull() && !defaults.isMap())
    {
        return failure("dialog.defaults must map a tool to its values: "
                       "{ in: { bin: box } }");
    }
    for (auto const& [tool, values] : defaults.entries())
    {
        ROBOTIK_TRY(within("dialog.defaults",
                           defaults.get({ tool, spec.defaults[tool] })));
    }
    return spec;
}

} // namespace robotik
