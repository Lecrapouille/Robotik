// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"

#include <cctype>
#include <mutex>
#include <stdexcept>

namespace robotik
{

// -----------------------------------------------------------------------------
//! @return @p p_text without spaces around it, in lower case (ASCII).
static std::string normalized(std::string_view p_text)
{
    std::string out(detail::trim(p_text));
    for (char& c : out)
    {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return out;
}

// -----------------------------------------------------------------------------
ScriptedLanguageModel::ScriptedLanguageModel(std::vector<Exchange> p_script)
    : m_script(std::move(p_script))
{
}

// -----------------------------------------------------------------------------
LanguageModel::Ticket ScriptedLanguageModel::submit(Request p_request)
{
    // The last sentence of the person: what the script matches.
    std::string heard;
    for (auto it = p_request.messages.rbegin(); it != p_request.messages.rend();
         ++it)
    {
        if (it->role == Message::Role::User)
        {
            heard = normalized(it->text);
            break;
        }
    }
    Exchange const* exchange = nullptr;
    for (Exchange const& line : m_script)
    {
        if (normalized(line.heard) == heard)
        {
            exchange = &line;
            break;
        }
    }
    Reply reply;
    if (p_request.answer_shape)
    {
        bool const unknown = exchange != nullptr && exchange->does_not_know;
        reply.calls.push_back(
            { p_request.answer_shape->name,
              { { "does_not_know", unknown ? "true" : "false" } } });
    }
    else if (exchange != nullptr)
    {
        reply.text = exchange->say;
        if (!exchange->call.empty())
        {
            reply.calls.push_back({ exchange->call, exchange->args });
        }
    }
    Ticket const ticket = m_next++;
    m_requests.push_back(std::move(p_request));
    m_replies.emplace(ticket, std::move(reply));
    return ticket;
}

// -----------------------------------------------------------------------------
std::optional<Result<LanguageModel::Reply>>
ScriptedLanguageModel::poll(Ticket p_ticket)
{
    auto const found = m_replies.find(p_ticket);
    if (found == m_replies.end())
    {
        return Result<Reply>(failure("no request with this ticket"));
    }
    Reply reply = std::move(found->second);
    m_replies.erase(found);
    return Result<Reply>(std::move(reply));
}

// -----------------------------------------------------------------------------
void ScriptedLanguageModel::cancel(Ticket p_ticket)
{
    m_replies.erase(p_ticket);
}

// ****************************************************************************
//! The providers of the program, by name. A host adds them before its first
//! mission, a test may add some while missions run on other threads (the
//! runs of an experiment): the mutex keeps the map whole.
// ****************************************************************************
namespace
{
struct Providers
{
    std::mutex mutex;
    std::map<std::string, LanguageModelMaker, std::less<>> makers;
};
} // namespace

// -----------------------------------------------------------------------------
//! @return The providers of the program, made at the first call.
static Providers& providers()
{
    static Providers s_providers;
    return s_providers;
}

// -----------------------------------------------------------------------------
void addLanguageModelProvider(std::string p_provider,
                              LanguageModelMaker p_maker)
{
    if (p_provider.empty() || p_provider == SCRIPTED_PROVIDER)
    {
        throw std::logic_error("addLanguageModelProvider: the provider '" +
                               p_provider + "' cannot be added");
    }
    if (!p_maker)
    {
        throw std::logic_error("addLanguageModelProvider: empty maker for '" +
                               p_provider + "'");
    }
    Providers& all = providers();
    std::lock_guard<std::mutex> const lock(all.mutex);
    if (!all.makers.emplace(p_provider, std::move(p_maker)).second)
    {
        throw std::logic_error("addLanguageModelProvider: the provider '" +
                               p_provider + "' is added twice");
    }
}

// -----------------------------------------------------------------------------
bool hasLanguageModelProvider(std::string_view p_provider)
{
    if (p_provider == SCRIPTED_PROVIDER)
    {
        return true;
    }
    Providers& all = providers();
    std::lock_guard<std::mutex> const lock(all.mutex);
    return all.makers.find(p_provider) != all.makers.end();
}

// -----------------------------------------------------------------------------
std::vector<std::string> getLanguageModelProviders()
{
    Providers& all = providers();
    std::lock_guard<std::mutex> const lock(all.mutex);
    std::vector<std::string> names;
    names.reserve(all.makers.size());
    for (auto const& entry : all.makers)
    {
        names.push_back(entry.first);
    }
    return names;
}

// -----------------------------------------------------------------------------
Result<std::unique_ptr<LanguageModel>> openLanguageModel(LlmSpec const& p_spec)
{
    std::string const where =
        p_spec.file.empty() ? std::string("llm") : p_spec.file.string();
    if (p_spec.provider == SCRIPTED_PROVIDER)
    {
        return failure(where + ": the scripted model is made by the dialog, "
                               "from its script");
    }
    LanguageModelMaker maker;
    {
        Providers& all = providers();
        std::lock_guard<std::mutex> const lock(all.mutex);
        auto const found = all.makers.find(p_spec.provider);
        if (found != all.makers.end())
        {
            maker = found->second;
        }
    }
    if (!maker)
    {
        std::string known;
        for (std::string const& name : getLanguageModelProviders())
        {
            known += ", " + name;
        }
        return failure(where +
                       ": this program has no language model provider '" +
                       p_spec.provider +
                       "' (known: " + std::string(SCRIPTED_PROVIDER) + known +
                       "); the providers openai and anthropic come with "
                       "robotik-llm-http (addHttpLanguageModels)");
    }
    // Made out of the lock: a maker may be slow (it reads the environment).
    return maker(p_spec);
}

} // namespace robotik
