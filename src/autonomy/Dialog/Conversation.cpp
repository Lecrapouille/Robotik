// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Dialog/Conversation.hpp"

#include "runtime/Common/Text.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <utility>

namespace robotik
{

//! Rules of the extraction, after the system text (the stable part of the
//! prompt).
static constexpr char const* EXTRACTION_RULES =
    "You help a person ask the robot for something. Read the whole "
    "exchange, including the first sentence of the person.\n"
    "- When the person asks for something one of your tools does, call that "
    "tool at once. Give each value the person said anywhere in the "
    "exchange; give \"unknown\" for a value nobody said: never guess it. "
    "The robot then asks the person for it: never ask yourself, never refuse "
    "because a value is missing.\n"
    "- For an argument with a list of values, use only these values: map the "
    "words of the person to them (\"the red one\" is red_cube). When several "
    "of them fit the words, give \"unknown\": the robot asks which one.\n"
    "- Write an hour as HH:MM, from the hour given below when the person "
    "says \"now\" or \"in ten minutes\".\n"
    "- When the person only talks or asks a question, answer in words from "
    "what you know below, and call no tool.\n"
    "- Write plain text, as spoken words: no Markdown, no LaTeX.";

//! The value a model gives for an argument nobody said. Small models fill
//! every argument of a list: this value lets them call the tool anyway.
static constexpr std::string_view UNKNOWN_VALUE = "unknown";

//! Rules of the classification of a reply.
static constexpr char const* CLASSIFY_RULES =
    "You classify the reply of a person to one question of the robot. "
    "does_not_know is true only when the person says they cannot tell or do "
    "not know the answer (\"I don't know\", \"je ne sais pas\", \"no idea\"). "
    "A vague, empty or off-topic reply is false. value is the answer the "
    "reply gives, if any. Answer by calling classify_reply.";

//! Rules to put into words what the robot says by itself.
static constexpr char const* PHRASE_RULES =
    "The robot must now say what is written below to the person. Say it in "
    "one short sentence, in your role and in the language you speak with "
    "them. Keep its meaning and every fact; add nothing. A question stays a "
    "question. Write only the sentence, as spoken words.";

// -----------------------------------------------------------------------------
//! @return "a=1, b=2" for the prompt.
static std::string listed(ToolArgs const& p_args)
{
    return p_args.empty()
               ? "none"
               : joined(p_args,
                        ", ",
                        [](auto const& p_arg)
                        { return p_arg.first + "=" + p_arg.second; });
}

// -----------------------------------------------------------------------------
Conversation::Conversation(DialogTools const& p_tools,
                           LanguageModel& p_model,
                           Settings p_settings)
    : m_tools(p_tools), m_model(p_model), m_settings(std::move(p_settings))
{
    for (std::string const& tool : m_settings.tools)
    {
        if (m_tools.findSpec(tool) == nullptr)
        {
            throw std::logic_error("Conversation: no tool named '" + tool +
                                   "'");
        }
    }
}

// -----------------------------------------------------------------------------
void Conversation::hear(std::string_view p_speaker, std::string_view p_text)
{
    m_inbox.emplace_back(std::string(p_speaker), std::string(p_text));
}

// -----------------------------------------------------------------------------
void Conversation::tell(std::string p_code,
                        std::string p_text,
                        std::string p_to)
{
    m_outbox.push_back({ .code = std::move(p_code),
                         .text = std::move(p_text),
                         .speaker = std::move(p_to) });
}

// -----------------------------------------------------------------------------
void Conversation::ask(std::string p_tool,
                       ToolArgs p_args,
                       std::string p_param,
                       std::string p_question,
                       std::string p_speaker)
{
    m_outbox.push_back({ .code = "ask_" + p_param,
                         .text = std::move(p_question),
                         .tool = std::move(p_tool),
                         .args = std::move(p_args),
                         .param = std::move(p_param),
                         .speaker = std::move(p_speaker) });
}

// -----------------------------------------------------------------------------
void Conversation::drop()
{
    std::erase_if(m_outbox,
                  [](Outgoing const& p_outgoing) noexcept
                  { return !p_outgoing.tool.empty(); });
    // A sentence being put into words is still said.
    bool const says = m_pending == Pending::Phrase && m_outgoing.tool.empty();
    if (m_pending != Pending::None && !says)
    {
        m_model.cancel(m_ticket);
        m_pending = Pending::None;
    }
    endRequest();
}

// -----------------------------------------------------------------------------
bool Conversation::withdraw(std::string_view p_tool)
{
    bool const asked = !m_tool.empty() && m_tool == p_tool;
    bool const saying =
        m_pending == Pending::Phrase && m_outgoing.tool == p_tool;
    if (asked || saying)
    {
        drop();
        return asked;
    }
    std::erase_if(m_outbox,
                  [p_tool](Outgoing const& p_outgoing) noexcept
                  { return p_outgoing.tool == p_tool; });
    return false;
}

// -----------------------------------------------------------------------------
Conversation::Step Conversation::speak(ObjectsByType const& p_objects)
{
    // A question waits for the end of the form being filled; a sentence
    // does not.
    auto const next = std::ranges::find_if(
        m_outbox,
        [this](Outgoing const& p_outgoing) noexcept
        { return p_outgoing.tool.empty() || m_tool.empty(); });
    if (next == m_outbox.end())
    {
        return Idle{};
    }
    m_outgoing = std::move(*next);
    m_outbox.erase(next);
    if (m_model.isInstant())
    {
        // A script knows the words of the persons, not those of the robot.
        return deliver({}, p_objects);
    }
    LanguageModel::Request request;
    request.messages.push_back({ LanguageModel::Message::Role::System,
                                 m_settings.system + "\n" + PHRASE_RULES });
    request.messages.push_back(
        { LanguageModel::Message::Role::User, m_outgoing.text });
    m_ticket = m_model.submit(std::move(request));
    m_pending = Pending::Phrase;
    return Thinking{};
}

// -----------------------------------------------------------------------------
Conversation::Step Conversation::deliver(std::string p_words,
                                         ObjectsByType const& p_objects)
{
    Outgoing out = std::exchange(m_outgoing, Outgoing{});
    std::string text =
        p_words.empty() ? std::move(out.text) : std::move(p_words);
    said(text);
    if (out.tool.empty())
    {
        return Say{ std::move(text),
                    std::move(out.code),
                    std::move(out.speaker) };
    }
    m_tool = std::move(out.tool);
    m_args = std::move(out.args);
    m_speaker = std::move(out.speaker);
    m_asked = out.param;
    m_question = text;
    m_questions = 1U;
    std::vector<std::string> choices;
    for (ToolProblem& problem : m_tools.check(m_tool, m_args, p_objects))
    {
        if (problem.param == out.param)
        {
            choices = std::move(problem.choices);
        }
    }
    return Ask{
        m_tool, std::move(out.param), std::move(text), std::move(choices)
    };
}

// -----------------------------------------------------------------------------
void Conversation::reset()
{
    m_messages.clear();
    m_inbox.clear();
    m_outbox.clear();
    m_speaker.clear();
    if (m_pending != Pending::None)
    {
        // Its reply belongs to the run that ends: the model forgets it.
        m_model.cancel(m_ticket);
    }
    m_pending = Pending::None;
    endRequest();
}

// -----------------------------------------------------------------------------
void Conversation::endRequest()
{
    m_tool.clear();
    m_args.clear();
    m_waived.clear();
    m_asked.clear();
    m_question.clear();
    m_reply.clear();
    m_questions = 0U;
}

// -----------------------------------------------------------------------------
void Conversation::said(std::string const& p_text)
{
    if (!p_text.empty())
    {
        m_messages.push_back(
            { LanguageModel::Message::Role::Assistant, p_text });
    }
}

// -----------------------------------------------------------------------------
bool Conversation::isOffered(std::string_view p_tool) const
{
    ToolSpec const* const spec = m_tools.findSpec(p_tool);
    if (spec == nullptr)
    {
        return false;
    }
    if (spec->answers_only)
    {
        return m_tool == p_tool; // The robot asks for it now.
    }
    return m_settings.tools.empty() ||
           std::find(m_settings.tools.begin(),
                     m_settings.tools.end(),
                     p_tool) != m_settings.tools.end();
}

// -----------------------------------------------------------------------------
std::optional<Conversation::Call> Conversation::hearKeyword()
{
    for (std::size_t i = 0U; i < m_inbox.size(); ++i)
    {
        std::string tool = m_tools.matchKeyword(m_inbox[i].second);
        if (tool.empty() || !isOffered(tool))
        {
            continue;
        }
        // What was said before it is no longer wanted.
        for (std::size_t k = 0U; k <= i; ++k)
        {
            m_messages.push_back(
                { LanguageModel::Message::Role::User, m_inbox[k].second });
        }
        std::string speaker = std::move(m_inbox[i].first);
        m_inbox.erase(m_inbox.begin(),
                      m_inbox.begin() + static_cast<std::ptrdiff_t>(i) + 1);
        drop();
        m_speaker = speaker;
        return Call{ std::move(tool), {}, {}, std::move(speaker) };
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
Conversation::Step Conversation::update(Describer const& p_context,
                                        ObjectsByType const& p_objects)
{
    // A keyword (stop) wins over everything: it does not wait for the model
    // that thinks, nor for the sentences heard before it.
    if (std::optional<Call> urgent = hearKeyword())
    {
        return std::move(*urgent);
    }
    if (m_pending != Pending::None)
    {
        std::optional<Result<LanguageModel::Reply>> reply =
            m_model.poll(m_ticket);
        if (!reply)
        {
            return Thinking{};
        }
        Pending const pending = m_pending;
        m_pending = Pending::None;
        if (pending == Pending::Phrase)
        {
            // Without words of the model, the plain ones: the robot never
            // stays silent because a server is down.
            return deliver(*reply
                               ? std::string(detail::trim(reply->value().text))
                               : std::string(),
                           p_objects);
        }
        if (!*reply)
        {
            std::string const why =
                "the language model failed: " + reply->error();
            endRequest();
            return GiveUp{ "model_error", why };
        }
        if (pending == Pending::Classify)
        {
            return onClassified(reply->value(), p_context, p_objects);
        }
        return onExtracted(reply->value(), p_objects);
    }
    // The robot fills a form with one person: the words of another one are
    // not an answer. They wait for the end of this request. A question for
    // nobody in particular is for the first who answers.
    bool const anybody = m_tool.empty() || m_speaker.empty();
    auto const next =
        anybody
            ? m_inbox.begin()
            : std::ranges::find(m_inbox,
                                m_speaker,
                                &std::pair<std::string, std::string>::first);
    if (next == m_inbox.end())
    {
        return speak(p_objects);
    }
    auto [speaker, text] = std::move(*next);
    m_inbox.erase(next);
    m_messages.push_back({ LanguageModel::Message::Role::User, text });

    if (anybody)
    {
        m_speaker = speaker;
    }
    if (!m_asked.empty())
    {
        m_reply = text;
        classify(text);
    }
    else
    {
        extract(p_context, p_objects);
    }
    // A model that answers at once (a script) gives its reply in this step.
    return update(p_context, p_objects);
}

// -----------------------------------------------------------------------------
void Conversation::extract(Describer const& p_context,
                           ObjectsByType const& p_objects)
{
    LanguageModel::Request request;
    std::string const rules = m_settings.system + "\n" + EXTRACTION_RULES;
    request.messages.push_back({ LanguageModel::Message::Role::System, rules });

    std::string now = "What you know now:\n" + p_context();
    if (!m_speaker.empty())
    {
        now += "\nThe person who speaks to you: " + m_speaker + ".";
    }
    if (!m_tool.empty())
    {
        now += "\nA request is in progress: " + m_tool +
               ". Values known: " + listed(m_args) + ". Call " + m_tool +
               " again with every value known so far and the new ones.";
    }
    if (!m_question.empty())
    {
        now += "\nThe robot asked the person: \"" + m_question + "\" (" +
               m_asked + ").";
    }
    if (!m_waived.empty())
    {
        now += "\nThe person does not know: " + choiceOf(m_waived) +
               ". Leave them out; do not guess them.";
    }
    request.messages.push_back({ LanguageModel::Message::Role::System, now });

    std::size_t const first = m_messages.size() > m_settings.max_messages
                                  ? m_messages.size() - m_settings.max_messages
                                  : 0U;
    request.messages.insert(request.messages.end(),
                            m_messages.begin() +
                                static_cast<std::ptrdiff_t>(first),
                            m_messages.end());

    // Every argument optional: the model gives what it found, the C++ asks
    // for the rest.
    for (ToolSpec& spec : m_tools.getSpecs(p_objects))
    {
        if (!isOffered(spec.name))
        {
            continue;
        }
        for (ParamSpec& param : spec.params)
        {
            param.required = false;
            if (!param.choices.empty())
            {
                param.choices.emplace_back(UNKNOWN_VALUE);
            }
            param.description +=
                std::string(param.description.empty() ? "" : " ") + "(\"" +
                std::string(UNKNOWN_VALUE) + "\" when nobody said it)";
        }
        request.tools.push_back(std::move(spec));
    }
    m_ticket = m_model.submit(std::move(request));
    m_pending = Pending::Extract;
}

// -----------------------------------------------------------------------------
void Conversation::classify(std::string_view p_reply)
{
    LanguageModel::Request request;
    request.messages.push_back({ LanguageModel::Message::Role::System,
                                 std::string(CLASSIFY_RULES) +
                                     "\nThe question was: \"" + m_question +
                                     "\"" });
    request.messages.push_back(
        { LanguageModel::Message::Role::User, std::string(p_reply) });
    request.answer_shape = ToolSpec{
        CLASSIFY_REPLY_TOOL,
        "Tells whether the person knows the answer.",
        { ParamSpec{ .name = "does_not_know",
                     .description = "True when the person does not know",
                     .type = ParamType::Boolean },
          ParamSpec{ .name = "value",
                     .description = "The answer given, if any",
                     .type = ParamType::Text,
                     .required = false } }
    };
    m_ticket = m_model.submit(std::move(request));
    m_pending = Pending::Classify;
}

// -----------------------------------------------------------------------------
Conversation::Step
Conversation::onClassified(LanguageModel::Reply const& p_reply,
                           Describer const& p_context,
                           ObjectsByType const& p_objects)
{
    bool unknown = false;
    for (LanguageModel::ToolCall const& call : p_reply.calls)
    {
        auto const found = call.args.find("does_not_know");
        if (call.name == CLASSIFY_REPLY_TOOL && found != call.args.end())
        {
            Result<bool> const value = detail::parseBoolean(found->second);
            unknown = value && value.value();
        }
    }
    if (unknown)
    {
        m_waived.push_back(m_asked);
        m_asked.clear();
        m_question.clear();
        return decide({}, p_objects);
    }
    extract(p_context, p_objects);
    return update(p_context, p_objects);
}

// -----------------------------------------------------------------------------
Conversation::Step
Conversation::onExtracted(LanguageModel::Reply const& p_reply,
                          ObjectsByType const& p_objects)
{
    LanguageModel::ToolCall const* call = nullptr;
    for (LanguageModel::ToolCall const& candidate : p_reply.calls)
    {
        if (isOffered(candidate.name))
        {
            call = &candidate;
            break;
        }
    }
    if (call == nullptr)
    {
        if (!p_reply.text.empty())
        {
            // An answer in words: the request in progress, if any, waits
            // for the next sentence.
            said(p_reply.text);
            return Say{ p_reply.text };
        }
        if (!m_tool.empty())
        {
            return decide({}, p_objects);
        }
        std::string const why = "Sorry, I did not understand.";
        said(why);
        return GiveUp{ "not_understood", why };
    }
    if (call->name != m_tool)
    {
        std::string const speaker = m_speaker;
        endRequest();
        m_speaker = speaker;
        m_tool = call->name;
    }
    ToolSpec const& spec = *m_tools.findSpec(m_tool);
    for (auto const& [name, value] : call->args)
    {
        bool const known = std::any_of(spec.params.begin(),
                                       spec.params.end(),
                                       [&name](ParamSpec const& p_param)
                                       { return p_param.name == name; });
        std::string_view const text = detail::trim(value);
        bool const unknown =
            text.size() == UNKNOWN_VALUE.size() &&
            std::equal(text.begin(),
                       text.end(),
                       UNKNOWN_VALUE.begin(),
                       [](char p_a, char p_b)
                       {
                           return std::tolower(
                                      static_cast<unsigned char>(p_a)) == p_b;
                       });
        if (known && !text.empty() && !unknown)
        {
            m_args[name] = value;
        }
    }
    return decide(p_reply.text, p_objects);
}

// -----------------------------------------------------------------------------
Conversation::Step Conversation::decide(std::string_view p_hint,
                                        ObjectsByType const& p_objects)
{
    ToolSpec const& spec = *m_tools.findSpec(m_tool);
    std::vector<ToolProblem> const problems =
        m_tools.check(m_tool, m_args, p_objects, m_waived);
    if (problems.empty())
    {
        for (ParamSpec const& param : spec.params)
        {
            bool const waived =
                std::find(m_waived.begin(), m_waived.end(), param.name) !=
                m_waived.end();
            if (waived && param.required && !param.fallback &&
                !spec.accepts_waived)
            {
                std::string const why =
                    "I cannot do it without the " + param.name + ".";
                endRequest();
                said(why);
                return GiveUp{ "cannot_fill", why };
            }
        }
        Call call{ m_tool, m_args, m_waived, m_speaker };
        endRequest();
        return call;
    }
    ToolProblem const& problem = problems.front();
    if (m_questions >= m_settings.max_questions)
    {
        std::string const why =
            "Sorry, I cannot get the " + problem.param + ".";
        endRequest();
        said(why);
        return GiveUp{ "too_many_questions", why };
    }
    ParamSpec const& param =
        *std::find_if(spec.params.begin(),
                      spec.params.end(),
                      [&problem](ParamSpec const& p_param)
                      { return p_param.name == problem.param; });

    std::string question;
    if (problem.kind == ToolProblem::Kind::Invalid)
    {
        m_args.erase(problem.param);
        question = problem.why + ". ";
    }
    if (!param.question.empty())
    {
        question += param.question;
    }
    else if (problem.kind == ToolProblem::Kind::Missing &&
             p_hint.find('?') != std::string_view::npos)
    {
        // The model phrased the question in the language of the person.
        question += std::string(detail::trim(p_hint));
    }
    else
    {
        question += "Which " + param.name + "?";
    }
    if (!problem.choices.empty() &&
        problem.kind == ToolProblem::Kind::Missing && param.question.empty() &&
        p_hint.find('?') == std::string_view::npos)
    {
        question.pop_back();
        question += ": " + choiceOf(problem.choices) + "?";
    }
    m_asked = problem.param;
    m_question = question;
    ++m_questions;
    said(question);
    return Ask{ m_tool, problem.param, question, problem.choices };
}

} // namespace robotik
