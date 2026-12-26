// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Conversation.hpp
//! The dialogue with one person that fills the arguments of a tool before
//! the robot calls it: the robot asks for what is missing and does not ask
//! again what the person does not know.
//!
//! One step at a time and without input or output of its own: the caller
//! gives the sentences heard (@c hear) and does what each step says (ask,
//! say, call). A language model reads the words; the C++ checks the values.
//!
//! @par Contract
//! - Promises: a tool is called only when every required argument is said
//!   and valid, or waived for a tool that accepts it; a question is not
//!   asked again after the person said they do not know; at most
//!   @c max_questions questions per request.
//! - Expects: @c update is called at each step of the robot, with what the
//!   robot believes now (never the truth).
//! - Errors: a model error ends the request with @c GiveUp "model_error".
// ****************************************************************************

#pragma once

#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"
#include "RobotIK/Autonomy/Dialog/Tools.hpp"

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace robotik
{

// ****************************************************************************
//! Fills the arguments of a tool by talking with one person.
//!
//! Why: a person rarely says everything at once ("take the cube" when there
//! are two); the robot must ask, but not ask what it already knows nor what
//! the person cannot tell. When: one per person the robot talks to, driven
//! by a skill that hears and speaks (@c ConverseSkill). How: the loop of the
//! Python decorator @c llm_form_fill, one step at a time:
//! 1. a sentence that holds a keyword of a tool calls it at once, also
//!    while the model thinks;
//! 2. otherwise the model reads the exchange and calls a tool with what it
//!    found (every argument optional), or answers in words;
//! 3. the C++ checks the values (@ref DialogTools::check); a wrong value or a
//!    missing required one makes the robot ask, naming the choices;
//! 4. the reply to a question is first classified by the model: "I do not
//!    know" waives the argument and it is not asked again;
//! 5. with every argument said, the step is @ref Call.
//!
//! Limits: one request at a time; a new tool named in the middle of a
//! request replaces it. While the robot fills the form of a person, the
//! sentences of the others wait: they are not answers. A keyword (stop) of
//! anybody passes.
//!
//! @code
//! robotik::Conversation talk(tools, model, {});
//! talk.hear("operator", "Take a cube");
//! robotik::Conversation::Step step = talk.update(context, objects);
//! if (auto const* ask = std::get_if<robotik::Conversation::Ask>(&step))
//!     speaker.say(ask->question);
//! @endcode
// ****************************************************************************
class Conversation
{
public:

    // ************************************************************************
    //! Settings of the conversation.
    // ************************************************************************
    struct Settings
    {
        //! Who the robot is, how and in which language it talks: the first
        //! words of the prompt, before the rules of the extraction.
        std::string system = "You are a robot that helps people. Answer in "
                             "one or two short sentences.";
        //! Tools the person may ask for; empty: every tool bound.
        std::vector<std::string> tools{};
        //! Questions at most for one request; then the robot gives up.
        std::uint32_t max_questions = 6U;
        //! Messages of the exchange given to the model, the last ones.
        std::uint32_t max_messages = 20U;
    };

    //! Writes what the robot knows now.
    using Describer = std::function<std::string()>;

    //! Nothing to do: no sentence to read.
    struct Idle
    {
    };

    //! The model thinks; call @ref update again at the next step.
    struct Thinking
    {
    };

    //! Ask the person for an argument.
    struct Ask
    {
        std::string tool;                 //!< Tool being filled.
        std::string param;                //!< Argument asked for.
        std::string question;             //!< Words to say.
        std::vector<std::string> choices; //!< Values the person may choose.
    };

    //! Say words: an answer, a greeting, a description.
    struct Say
    {
        std::string text; //!< Words to say.
        //! Name of the sentence, for the story and the reports: @c say for
        //! an answer, else the one given to @ref tell.
        std::string code = "say";
        //! For whom, when the robot speaks first (@ref tell); empty: the
        //! person it talks with.
        std::string to{};
    };

    //! Call a tool: every argument is said or waived.
    struct Call
    {
        std::string tool; //!< Tool to call.
        ToolArgs args;    //!< Values said.
        std::vector<std::string>
            waived;          //!< Arguments the person does not know.
        std::string speaker; //!< Who asked.
    };

    //! The request ends without a call.
    struct GiveUp
    {
        //! @c not_understood, @c cannot_fill, @c too_many_questions,
        //! @c model_error.
        std::string code;
        std::string why; //!< Words for the person.
    };

    //! What the caller must do now.
    using Step = std::variant<Idle, Thinking, Ask, Say, Call, GiveUp>;

    // -------------------------------------------------------------------------
    //! @param p_tools The tools; they must outlive the conversation.
    //! @param p_model The model; it must outlive the conversation.
    //! @param p_settings Settings.
    //! @throws std::logic_error when @c p_settings.tools names an unknown tool.
    // -------------------------------------------------------------------------
    Conversation(DialogTools const& p_tools,
                 LanguageModel& p_model,
                 Settings p_settings);

    // -------------------------------------------------------------------------
    //! Gives a sentence the person said. It is read at the next
    //! @ref update that is not waiting for the model.
    //! @param p_speaker Who said it, as the robot knows them.
    //! @param p_text The words.
    // -------------------------------------------------------------------------
    void hear(std::string_view p_speaker, std::string_view p_text);

    // -------------------------------------------------------------------------
    //! The robot says something nobody asked for: a goal is done, or cannot
    //! be. @ref update gives it as a @ref Say. A real language model says it
    //! with its own words, in the language and the role of the system text;
    //! the scripted one keeps @p p_text, as does a model that fails.
    //! @param p_code Name of the sentence.
    //! @param p_text What to say, in plain words.
    //! @param p_to For whom; empty: the person the robot talks with.
    // -------------------------------------------------------------------------
    void tell(std::string p_code, std::string p_text, std::string p_to = {});

    // -------------------------------------------------------------------------
    //! The robot asks a question nobody expects: it opens the form of a tool
    //! with what it knows, and asks for one argument. The reply is read as
    //! any other: a value calls the tool, "I do not know" gives it up. Waits
    //! for the end of the request in progress. The words are chosen as for
    //! @ref tell.
    //! @param p_tool A tool offered.
    //! @param p_args Arguments the robot knows.
    //! @param p_param Argument to ask for.
    //! @param p_question The question, in plain words.
    //! @param p_speaker Whom it asks.
    // -------------------------------------------------------------------------
    void ask(std::string p_tool,
             ToolArgs p_args,
             std::string p_param,
             std::string p_question,
             std::string p_speaker);

    // -------------------------------------------------------------------------
    //! Gives up the request in progress and the questions not asked yet (a
    //! person who went away). The exchange stays.
    // -------------------------------------------------------------------------
    void drop();

    // -------------------------------------------------------------------------
    //! Gives up a question of @ref ask that nobody needs any more. The
    //! sentences of the persons and the other questions stay.
    //! @param p_tool The tool given to @ref ask.
    //! @return True when it was asked: a person may be about to answer.
    // -------------------------------------------------------------------------
    bool withdraw(std::string_view p_tool);

    // -------------------------------------------------------------------------
    //! Advances the conversation by one step.
    //! @param p_context Gives what the robot knows now, in words (the
    //!   beliefs, the activity, the hour): see @c describe. Called only when
    //!   a sentence goes to the model.
    //! @param p_objects The objects the robot knows, by PDDL type.
    //! @return What to do now. @ref Ask and @ref Say are already written in
    //!   the exchange as said by the robot.
    // -------------------------------------------------------------------------
    Step update(Describer const& p_context, ObjectsByType const& p_objects);

    //! Same with a text written before.
    Step update(std::string const& p_context, ObjectsByType const& p_objects)
    {
        return update([&p_context] { return p_context; }, p_objects);
    }

    // -------------------------------------------------------------------------
    //! Forgets the exchange and the request in progress (a new run).
    // -------------------------------------------------------------------------
    void reset();

    // -------------------------------------------------------------------------
    //! @return True while the model thinks.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isThinking() const
    {
        return m_pending != Pending::None;
    }

    // -------------------------------------------------------------------------
    //! @return True when the robot asked the person a question and waits
    //!   for the reply.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isWaitingForAnswer() const
    {
        return !m_asked.empty();
    }

    // -------------------------------------------------------------------------
    //! @return True when a sentence was heard and not read yet.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasUnread() const
    {
        return !m_inbox.empty();
    }

    // -------------------------------------------------------------------------
    //! @return True when the robot has something to say or to ask and did
    //!   not yet (@ref tell, @ref ask).
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasToSpeak() const
    {
        return !m_outbox.empty();
    }

    // -------------------------------------------------------------------------
    //! @return Whom the robot talks with: who said the sentence read last, or
    //!   whom it asks a question. Another person who speaks meanwhile does
    //!   not change it.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getSpeaker() const
    {
        return m_speaker;
    }

    // -------------------------------------------------------------------------
    //! @return The tool being filled, or empty.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::string const& getTool() const
    {
        return m_tool;
    }

    // -------------------------------------------------------------------------
    //! @return The exchange, oldest first (user and assistant messages).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<LanguageModel::Message> const& getMessages() const
    {
        return m_messages;
    }

private:

    //! What the robot says or asks by itself.
    struct Outgoing
    {
        std::string code;     //!< Name of the sentence.
        std::string text;     //!< Plain words.
        std::string tool{};   //!< Tool of a question; empty: a sentence.
        ToolArgs args{};      //!< Arguments known.
        std::string param{};  //!< Argument asked for.
        std::string speaker{}; //!< Whom the robot asks or tells.
    };

    // -------------------------------------------------------------------------
    //! Looks for a keyword in every sentence not read yet. Found: the request
    //! in progress, the thought of the model and the sentences before it are
    //! dropped.
    //! @return The tool to call, or nothing.
    // -------------------------------------------------------------------------
    std::optional<Call> hearKeyword();

    // -------------------------------------------------------------------------
    //! Starts to say the first sentence that can be said now.
    // -------------------------------------------------------------------------
    Step speak(ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Says @ref m_outgoing with these words.
    // -------------------------------------------------------------------------
    Step deliver(std::string p_words, ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Sends the extraction request.
    // -------------------------------------------------------------------------
    void extract(Describer const& p_context, ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Sends the classification of the reply to the last question.
    // -------------------------------------------------------------------------
    void classify(std::string_view p_reply);

    // -------------------------------------------------------------------------
    //! Reads the reply of the extraction.
    // -------------------------------------------------------------------------
    Step onExtracted(LanguageModel::Reply const& p_reply,
                     ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Reads the reply of the classification.
    // -------------------------------------------------------------------------
    Step onClassified(LanguageModel::Reply const& p_reply,
                      Describer const& p_context,
                      ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Asks, calls or gives up from the arguments known now.
    // -------------------------------------------------------------------------
    Step decide(std::string_view p_hint, ObjectsByType const& p_objects);

    // -------------------------------------------------------------------------
    //! Ends the request.
    // -------------------------------------------------------------------------
    void endRequest();

    // -------------------------------------------------------------------------
    //! Writes what the robot says in the exchange.
    // -------------------------------------------------------------------------
    void said(std::string const& p_text);

    // -------------------------------------------------------------------------
    //! @return True when the tool is offered to the person.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isOffered(std::string_view p_tool) const;

private:

    //! What the model is asked now.
    enum class Pending : std::uint8_t
    {
        None,     //!< Nothing.
        Extract,  //!< Which tool and which values.
        Classify, //!< Whether a reply means "I do not know".
        Phrase,   //!< The words of what the robot says by itself.
    };

    DialogTools const& m_tools; //!< The tools.
    LanguageModel& m_model;     //!< The model.
    Settings m_settings;        //!< Settings.

    std::vector<LanguageModel::Message> m_messages; //!< The exchange.
    std::deque<std::pair<std::string, std::string>>
        m_inbox;                       //!< Heard, not read.
    std::deque<Outgoing> m_outbox;     //!< To say, not said.
    Outgoing m_outgoing;               //!< Being put into words.
    std::string m_speaker;             //!< Who asks the request in progress.
    std::string m_tool;                //!< Tool being filled.
    ToolArgs m_args;                   //!< Values said.
    std::vector<std::string> m_waived; //!< Arguments the person does not know.
    std::string m_asked;               //!< Argument asked last, or empty.
    std::string m_question;            //!< The words of that question.
    std::string m_reply;               //!< The reply being classified.
    std::uint32_t m_questions = 0U;    //!< Questions asked for this request.
    Pending m_pending = Pending::None; //!< What the model is asked now.
    LanguageModel::Ticket m_ticket = 0U; //!< Its ticket.
};

} // namespace robotik
