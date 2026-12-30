// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file DialogFile.hpp
//! Reads the files of a conversation with the robot: the @c dialog: section
//! of a scenario, the language model it talks to (@c x.llm.yaml) and the
//! replies of the scripted model used by the tests (@c x.dialog_script.yaml).
//!
//! A scenario names its model by a name, not a file: the model depends on
//! the computer (what is installed, which keys exist), not on the package.
//! The name @c qwen is the file @c qwen.llm.yaml of the first folder of
//! @ref llmRoots that has it. Without @c model:, the dialog plays its
//! script (the tests). A host replaces the model of every dialog with
//! @c ScenarioSource::llm (@c robotik-run @c --llm, the Model list of the
//! Conversation panel), as an experiment replaces @c scenario.dialog.model.
//!
//! @code{.yaml}
//! # scenarios/pick_and_place_chat.scenario.yaml
//! dialog:
//!   system: You are a robot arm. Answer in French.   # first words of the prompt
//!   user: [ "Prends un cube et mets-le dans le bac.", "Le rouge." ]
//!   defaults: { in: { bin: box } }       # never asked
//!   script: scenarios/pick_and_place_chat.dialog_script.yaml
//!   narrate: true
//!   on_busy: refuse                      # refuse | replace
//!
//! # data/llms/qwen.llm.yaml (or ~/.config/robotik/llms/qwen.llm.yaml)
//! llm:
//!   provider: openai                     # openai | anthropic | scripted
//!   url: http://localhost:11434/v1
//!   model: qwen3:4b
//!   api_key_env: ""                      # name of the variable, never the key
//!   max_tokens: 8192
//!   timeout: 240
//!
//! # scenarios/chat.dialog_script.yaml
//! exchanges:
//!   - heard: "Take the red cube and put it in the bin."
//!     call: achieve_in
//!     args: { graspable: red_cube }
//!   - { heard: "I do not know", does_not_know: true }
//! @endcode
//!
//! The scenario never lists what a person may ask: the C++ decides it
//! (@ref robotik::MissionDialog). The keys @c tools, @c goals, @c role and
//! @c language of older files are load errors that name what replaces them.
//!
//! @par Contract
//! - Promises: an unknown key, an empty provider, a model name
//!   that no folder has, a script out of the package give a @c Result
//!   failure, never an exception. A file never holds a key: @c api_key_env
//!   names an environment variable.
//! - Expects: the script path relative to the package root (@ref packageFile).
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Mission/MissionSpec.hpp"
#include "RobotIK/Simulation/Cell/CellDesc.hpp"
#include "RobotIK/Simulation/Config/ConfigNode.hpp"

#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

//! The model of a dialog without @c model:: its script, no network.
inline constexpr std::string_view SCRIPTED_LLM = "scripted";

// ----------------------------------------------------------------------------
//! The folders where the models are found, first wins:
//! @li @c $XDG_CONFIG_HOME/robotik/llms (default @c ~/.config/robotik/llms):
//!   the models of this computer;
//! @li @c share/robotik/llms of the install prefix of the executable (a link
//!   to @c data/llms in a build folder);
//! @li @c data/llms next to the build folder of the executable.
//! @return The folders that exist.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<std::filesystem::path> llmRoots();

// ----------------------------------------------------------------------------
//! The models a person can choose (the Model list of the Conversation panel).
//! @return Name (file name without @c .llm.yaml) -> file, from
//!   @ref llmRoots; the first folder wins for a name. Without the
//!   scripted model, which needs no file.
// ----------------------------------------------------------------------------
[[nodiscard]] std::map<std::string, std::filesystem::path, std::less<>>
findLlmFiles();

// ----------------------------------------------------------------------------
//! Reads the model of a name.
//! @param p_name A name of @ref findLlmFiles, or @ref SCRIPTED_LLM (or
//!   empty) for the script.
//! @return The model, or why it cannot be read: an unknown name lists the
//!   folders searched and the names found.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<LlmSpec> findLlm(std::string_view p_name);

// ----------------------------------------------------------------------------
//! Reads an @c x.llm.yaml file.
//! @param p_file The file.
//! @return The model, or why the file is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<LlmSpec> readLlmFile(std::filesystem::path const& p_file);

// ----------------------------------------------------------------------------
//! Reads an @c x.dialog_script.yaml file.
//! @param p_file The file.
//! @return The exchanges in order, or why the file is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::vector<ScriptedLanguageModel::Exchange>>
readDialogScript(std::filesystem::path const& p_file);

// ----------------------------------------------------------------------------
//! Reads the @c dialog: section of a scenario and the files it names.
//! @param p_root The package root.
//! @param p_node The section.
//! @return The dialog, or why it is wrong.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<DialogSpec> readDialog(std::filesystem::path const& p_root,
                                            ConfigNode const& p_node);

} // namespace robotik
