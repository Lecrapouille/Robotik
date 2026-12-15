// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file LanguageModel.hpp
//! What the robot asks a language model (an LLM): read the words of a person
//! and choose a tool with its arguments, or answer in words.
//!
//! The interface does not know the network. A program chooses which
//! providers it offers: @ref robotik::addLanguageModelProvider adds the
//! maker of the models of a provider name (@c openai, @c anthropic: the
//! library robotik-llm-http, linked by the hosts), and
//! @ref robotik::openLanguageModel makes the model an @c x.llm.yaml names. A
//! test uses @ref robotik::ScriptedLanguageModel, which answers from a script
//! at once and always the same way.
//!
//! @par Contract
//! - Promises: @c submit never blocks; @c poll gives each reply once;
//!   @c cancel forgets a ticket, and its reply never comes.
//! - Expects: the caller polls until it gets the reply, or cancels the
//!   ticket. Providers are added before the first mission opens, by the
//!   program (a host, an application), never by a plugin: a plugin library
//!   is unloaded, and the maker would point into it.
//! - Errors: a network or format error is a failed @c Result from @c poll,
//!   never an exception. An unknown provider is a failed @c Result from
//!   @c openLanguageModel.
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Dialog/Tools.hpp"
#include "RobotIK/Common/Math.hpp"
#include "RobotIK/Common/Result.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! A language model, as a @c x.llm.yaml file describes it.
//!
//! @code{.yaml}
//! llm:
//!   provider: openai                 # openai | anthropic | scripted
//!   url: http://localhost:11434/v1   # Ollama
//!   model: qwenlocal
//!   api_key_env: ""                  # the name of the variable, never the key
//! @endcode
// ****************************************************************************
struct LlmSpec
{
    //! @c openai (OpenAI, Ollama, llama.cpp: the OpenAI chat format),
    //! @c anthropic (Claude), another provider the program added
    //! (@ref addLanguageModelProvider), or @c scripted (the replies of the
    //! script of the dialog, the default: no network).
    std::string provider = "scripted";
    //! Address of the API: @c http://localhost:11434/v1 for Ollama.
    std::string url{};
    //! Name of the model: @c qwenlocal, @c claude-opus-5-5.
    std::string model{};
    //! Name of the environment variable that holds the key, never the key
    //! itself; empty for a local model.
    std::string api_key_env{};
    //! Randomness of the replies; unset: the default of the model. The
    //! Anthropic API refuses it and ignores it there.
    std::optional<double> temperature{};
    //! Longest reply, in tokens.
    std::uint32_t max_tokens = 1024U;
    //! Longest wait for a reply (wall clock).
    Seconds timeout{ 30.0 };
    //! Loads the model before the run starts, with a request of one token,
    //! as a robot loads it when it boots: a local server (Ollama) loads the
    //! weights at the first request, which takes tens of seconds. The
    //! simulated time starts when the model is ready. Not needed for a
    //! model in the cloud, whose weights are always loaded.
    bool warm_up = true;
    //! The file it was read from (@c x.llm.yaml), for the report.
    std::filesystem::path file{};
    //! When set, every exchange is written there as a
    //! @c x.dialog_script.yaml, to replay the session without the model.
    std::filesystem::path record{};
};

//! The provider of the scripted model, the default: no network.
inline constexpr std::string_view SCRIPTED_PROVIDER = "scripted";

// ****************************************************************************
//! A language model behind a request / reply interface that never blocks.
//!
//! Why: a model answers in a few seconds; the robot keeps on running while
//! it thinks. When: one per mission, shared by its conversations. How:
//! @ref submit sends a request and gives a ticket; @ref poll gives the reply
//! of the ticket when it is there. Limits: one reply per ticket; the order of
//! the replies is the order of the tickets for the classes of this project.
//!
//! @code
//! robotik::LanguageModel::Ticket const ticket = model.submit(request);
//! while (!(reply = model.poll(ticket))) { step(); }
//! @endcode
// ****************************************************************************
class LanguageModel
{
public:

    // ************************************************************************
    //! One message of the exchange.
    // ************************************************************************
    struct Message
    {
        //! Who writes it.
        enum class Role : std::uint8_t
        {
            System,    //!< Rules and context, from the robot program.
            User,      //!< What a person said.
            Assistant, //!< What the robot said.
        };

        Role role = Role::User; //!< Who writes it.
        std::string text;       //!< The words.
    };

    // ************************************************************************
    //! What the model must read and may call.
    // ************************************************************************
    struct Request
    {
        //! The exchange, oldest first; system messages first.
        std::vector<Message> messages;
        //! Tools the model may call.
        std::vector<ToolSpec> tools;
        //! When set, the model must answer by calling this one tool (a
        //! structured answer, such as the classification of a reply).
        std::optional<ToolSpec> answer_shape;
    };

    // ************************************************************************
    //! A tool the model called, with the values it found, as text.
    // ************************************************************************
    struct ToolCall
    {
        std::string name; //!< Name of the tool.
        ToolArgs args;    //!< Values by argument name.
    };

    // ************************************************************************
    //! What the model answered.
    // ************************************************************************
    struct Reply
    {
        std::string text;            //!< Words, possibly empty.
        std::vector<ToolCall> calls; //!< Tools called, possibly none.
    };

    //! Identifies a request until its reply is taken.
    using Ticket = std::uint64_t;

    virtual ~LanguageModel() = default;

    // -------------------------------------------------------------------------
    //! Sends a request. Never blocks.
    //! @param p_request What to read and what may be called.
    //! @return The ticket to poll.
    // -------------------------------------------------------------------------
    virtual Ticket submit(Request p_request) = 0;

    // -------------------------------------------------------------------------
    //! @param p_ticket A ticket of @ref submit whose reply is not taken yet.
    //! @return Empty while the model thinks; then the reply, or why there is
    //!   none (network, time out, format). The reply is given once.
    // -------------------------------------------------------------------------
    virtual std::optional<Result<Reply>> poll(Ticket p_ticket) = 0;

    // -------------------------------------------------------------------------
    //! Forgets a request whose reply is not wanted any more (a new run, a
    //! request replaced). Never blocks: a request in the queue is dropped, a
    //! reply ready is freed, and a request in progress ends without reply.
    //! A later @ref poll of the ticket gives a failure, never the reply.
    //! @param p_ticket A ticket of @ref submit; an unknown or taken one is
    //!   ignored.
    // -------------------------------------------------------------------------
    virtual void cancel(Ticket p_ticket) = 0;

    // -------------------------------------------------------------------------
    //! @return True for a model that answers at once, a mock (the scripted
    //!   model): its replies take no time. False for a real model, whose
    //!   delay is wall time (@c MissionDialog::isThinkingInWallTime).
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool isInstant() const
    {
        return false;
    }

    // -------------------------------------------------------------------------
    //! @return False while the model loads before its first request (a local
    //!   server reads its weights): a robot does not start its job before
    //!   its model is ready, and a host does not start the clock. True for
    //!   a model with nothing to load, and after a failed load (the first
    //!   request then gives the error).
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual bool isReady() const
    {
        return true;
    }

    // -------------------------------------------------------------------------
    //! @return A short name for the trace and the run report
    //!   ("scripted", "openai:qwenlocal").
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual std::string getName() const = 0;
};

// ****************************************************************************
//! A language model that answers from a script: the same reply to the same
//! sentence, at once. The mock of the tests and of the runs in CI.
//!
//! Each exchange matches the last sentence a person said (case and spaces
//! around it ignored). A request with an @c answer_shape (the classification
//! of a reply) gets the call of that shape with @c does_not_know set from the
//! exchange; any other request gets the tool call or the words of the
//! exchange. A sentence the script does not know gets an empty reply: the
//! conversation says it did not understand.
//!
//! @code
//! robotik::ScriptedLanguageModel model({
//!     { .heard = "Prends le cube rouge", .call = "put", .args = { { "object", "red_cube" } } },
//!     { .heard = "Je ne sais pas", .does_not_know = true } });
//! @endcode
// ****************************************************************************
class ScriptedLanguageModel final: public LanguageModel
{
public:

    // ************************************************************************
    //! One line of the script.
    // ************************************************************************
    struct Exchange
    {
        std::string heard;          //!< Sentence of the person.
        std::string call{};         //!< Tool to call; empty: none.
        ToolArgs args{};            //!< Its values.
        std::string say{};          //!< Words of the reply.
        bool does_not_know = false; //!< Answer to the classification.
    };

    // -------------------------------------------------------------------------
    //! @param p_script The exchanges, tried in order.
    // -------------------------------------------------------------------------
    explicit ScriptedLanguageModel(std::vector<Exchange> p_script);

    Ticket submit(Request p_request) override;
    std::optional<Result<Reply>> poll(Ticket p_ticket) override;
    void cancel(Ticket p_ticket) override;

    [[nodiscard]] std::string getName() const override
    {
        return "scripted";
    }

    [[nodiscard]] bool isInstant() const override
    {
        return true;
    }

    // -------------------------------------------------------------------------
    //! @return Every request received, in order: what a test checks.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<Request> const& getRequests() const
    {
        return m_requests;
    }

private:

    //! The script.
    std::vector<Exchange> m_script;
    //! Requests received.
    std::vector<Request> m_requests;
    //! Replies not taken yet, by ticket.
    std::map<Ticket, Reply> m_replies;
    //! Next ticket.
    Ticket m_next = 1U;
};

//! Name of the tool of the structured answer that classifies a reply.
inline constexpr char const* CLASSIFY_REPLY_TOOL = "classify_reply";

//! Makes the model of an @c x.llm.yaml, or says why it cannot (no key in the
//! environment, no address).
using LanguageModelMaker =
    std::function<Result<std::unique_ptr<LanguageModel>>(LlmSpec const&)>;

// ----------------------------------------------------------------------------
//! Offers a provider to every mission of the program: a dialog whose
//! @c x.llm.yaml names it gets its model from @p p_maker. Call it at the
//! start of the program, before a mission opens.
//! @code
//! robotik::addHttpLanguageModels(); // openai, anthropic (robotik-llm-http)
//! @endcode
//! @param p_provider The name of @ref LlmSpec::provider; not @c scripted.
//! @param p_maker Makes a model of this provider.
//! @throw std::logic_error for a provider added twice, @c scripted, or an
//!   empty maker.
// ----------------------------------------------------------------------------
void addLanguageModelProvider(std::string p_provider,
                              LanguageModelMaker p_maker);

// ----------------------------------------------------------------------------
//! @return True when the program offers @p p_provider; always true for
//!   @c scripted.
// ----------------------------------------------------------------------------
[[nodiscard]] bool hasLanguageModelProvider(std::string_view p_provider);

// ----------------------------------------------------------------------------
//! @return The providers the program offers, sorted, without @c scripted.
// ----------------------------------------------------------------------------
[[nodiscard]] std::vector<std::string> getLanguageModelProviders();

// ----------------------------------------------------------------------------
//! Makes the model @p p_spec names, with the maker of its provider.
//! @param p_spec An @c x.llm.yaml whose provider is not @c scripted (the
//!   scripted model needs the script of the dialog: the dialog makes it).
//! @return The model, or why it cannot be made: a provider the program does
//!   not offer (a host without robotik-llm-http, the web page), or the error
//!   of the maker.
// ----------------------------------------------------------------------------
[[nodiscard]] Result<std::unique_ptr<LanguageModel>>
openLanguageModel(LlmSpec const& p_spec);

} // namespace robotik
