// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Planning/InferenceEngine.hpp"

#include <algorithm>
#include <map>
#include <mutex>
#include <stdexcept>

namespace robotik
{

// ****************************************************************************
//! The rule languages of the program, by extension. The mutex keeps the map
//! whole when the runs of an experiment open on several threads.
// ****************************************************************************
namespace
{
struct Engines
{
    std::mutex mutex;
    std::map<std::string, InferenceEngineMaker, std::less<>> makers;
};
} // namespace

// -----------------------------------------------------------------------------
//! @return The engines of the program, made at the first call.
static Engines& engines()
{
    static Engines s_engines;
    return s_engines;
}

// -----------------------------------------------------------------------------
void addInferenceEngine(std::string p_extension, InferenceEngineMaker p_maker)
{
    if (!p_extension.starts_with('.') || !p_maker)
    {
        throw std::logic_error("addInferenceEngine: '" + p_extension +
                               "' needs an extension (.pl) and a maker");
    }
    Engines& all = engines();
    std::lock_guard<std::mutex> const lock(all.mutex);
    if (!all.makers.emplace(p_extension, std::move(p_maker)).second)
    {
        throw std::logic_error("addInferenceEngine: '" + p_extension +
                               "' is added twice");
    }
}

// -----------------------------------------------------------------------------
bool hasInferenceEngine(std::string const& p_extension)
{
    Engines& all = engines();
    std::lock_guard<std::mutex> const lock(all.mutex);
    return all.makers.contains(p_extension);
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<InferenceEngine>>
openRules(std::vector<std::filesystem::path> const& p_files,
          std::vector<PredicateName> const& p_given)
{
    if (p_files.empty())
    {
        return failure("rules: no file");
    }
    std::string const extension = p_files.front().extension().string();
    for (std::filesystem::path const& file : p_files)
    {
        if (file.extension() != extension)
        {
            return failure("rules: " + file.filename().string() +
                           ": one language per mission, not " + extension +
                           " and " + file.extension().string());
        }
    }
    InferenceEngineMaker maker;
    {
        Engines& all = engines();
        std::lock_guard<std::mutex> const lock(all.mutex);
        if (auto const found = all.makers.find(extension);
            found != all.makers.end())
        {
            maker = found->second;
        }
    }
    if (!maker)
    {
        return failure("rules: this program does not read '" + extension +
                       "' files; Prolog (.pl) comes with librobotik-prolog, "
                       "built when SWI-Prolog is installed "
                       "(apt install swi-prolog-nox)");
    }
    std::unique_ptr<InferenceEngine> engine = maker();
    ROBOTIK_TRY(engine->load(p_files, p_given));
    return engine;
}

} // namespace robotik
