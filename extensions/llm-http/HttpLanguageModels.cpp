// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file HttpLanguageModels.cpp
//! The language models over HTTP: the OpenAI chat format (OpenAI, Ollama,
//! llama.cpp server, vLLM) and the Anthropic Messages API (Claude). The
//! formats, the transport and the worker thread stay in this file; the rest
//! of the program sees a @c robotik::LanguageModel.
// ****************************************************************************

#include "HttpLanguageModels.hpp"

#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"

#include "Compages/Core/NotCopiable.hpp"

#ifndef CPPHTTPLIB_OPENSSL_SUPPORT
#    define CPPHTTPLIB_OPENSSL_SUPPORT
#endif
#include <httplib.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace robotik
{

namespace
{

using Json = nlohmann::json;

// ----------------------------------------------------------------------------
//! The JSON schema of the arguments of a tool.
static Json schemaOf(ToolSpec const& p_tool)
{
    Json properties = Json::object();
    Json required = Json::array();
    for (ParamSpec const& param : p_tool.params)
    {
        Json property;
        std::string description = param.description;
        switch (param.type)
        {
            case ParamType::Integer:
                property["type"] = "integer";
                break;
            case ParamType::Number:
                property["type"] = "number";
                break;
            case ParamType::Boolean:
                property["type"] = "boolean";
                break;
            case ParamType::Time:
                property["type"] = "string";
                description += " (HH:MM)";
                break;
            case ParamType::Text:
            case ParamType::Entity:
            case ParamType::Choice:
                property["type"] = "string";
                break;
        }
        if (!param.unit.empty())
        {
            description += " (in " + param.unit + ")";
        }
        if (!param.examples.empty())
        {
            description += ". Examples:";
            for (std::string const& example : param.examples)
            {
                description += " " + example;
            }
        }
        if (!param.choices.empty())
        {
            property["enum"] = param.choices;
        }
        property["description"] = description;
        properties[param.name] = std::move(property);
        if (param.required)
        {
            required.push_back(param.name);
        }
    }
    return Json{ { "type", "object" },
                 { "properties", std::move(properties) },
                 { "required", std::move(required) } };
}

// ----------------------------------------------------------------------------
//! The value of an argument as text: a string as it is, other values as
//! JSON (12, 0.5, true); null: absent.
static std::optional<std::string> textOf(Json const& p_value)
{
    if (p_value.is_null())
    {
        return std::nullopt;
    }
    if (p_value.is_string())
    {
        return p_value.get<std::string>();
    }
    return p_value.dump();
}

// ----------------------------------------------------------------------------
//! The arguments of a tool call, as text by name.
static ToolArgs argsOf(Json const& p_input)
{
    ToolArgs args;
    Json input = p_input;
    if (input.is_string())
    {
        // OpenAI gives the arguments as a JSON text.
        input = Json::parse(input.get<std::string>(), nullptr, false);
    }
    if (!input.is_object())
    {
        return args;
    }
    for (auto const& [name, value] : input.items())
    {
        if (std::optional<std::string> text = textOf(value))
        {
            args[name] = std::move(*text);
        }
    }
    return args;
}

// ----------------------------------------------------------------------------
//! Removes the thinking of a model that writes it in its text
//! (<think>...</think>), and spaces at both ends. The rest of the text is
//! kept as the model wrote it, so a bad answer shows as it is.
static std::string withoutThinking(std::string p_text)
{
    std::size_t const end = p_text.rfind("</think>");
    if (end != std::string::npos)
    {
        p_text.erase(0U, end + 8U);
    }
    std::size_t const first = p_text.find_first_not_of(" \t\r\n");
    std::size_t const last = p_text.find_last_not_of(" \t\r\n");
    return first == std::string::npos ? std::string{}
                                      : p_text.substr(first, last - first + 1U);
}

// ----------------------------------------------------------------------------
//! Tool calls a model wrote in its text instead of its tool calls
//! (<tool_call>{"name": ..., "arguments": ...}</tool_call>, the format of
//! Qwen), and the text without them.
static std::vector<LanguageModel::ToolCall> callsInText(std::string& p_text)
{
    std::vector<LanguageModel::ToolCall> calls;
    static constexpr std::string_view OPEN = "<tool_call>";
    static constexpr std::string_view CLOSE = "</tool_call>";
    for (std::size_t start = p_text.find(OPEN); start != std::string::npos;
         start = p_text.find(OPEN))
    {
        std::size_t const stop = p_text.find(CLOSE, start);
        std::size_t const end =
            stop == std::string::npos ? p_text.size() : stop + CLOSE.size();
        Json const call = Json::parse(
            p_text.substr(start + OPEN.size(),
                          (stop == std::string::npos ? p_text.size() : stop) -
                              start - OPEN.size()),
            nullptr,
            false);
        if (call.is_object() && call.contains("name"))
        {
            calls.push_back(
                { call["name"].get<std::string>(),
                  argsOf(call.value("arguments", Json::object())) });
        }
        p_text.erase(start, end - start);
    }
    return calls;
}

// ****************************************************************************
//! What differs between two HTTP APIs: the path, the headers, the request
//! written and the reply read. No state: the model owns one for its life.
// ****************************************************************************
class ApiFormat
{
public:

    using Request = LanguageModel::Request;
    using Reply = LanguageModel::Reply;
    using Message = LanguageModel::Message;

    virtual ~ApiFormat() = default;
    //! Path of the request after the prefix of the address.
    [[nodiscard]] virtual std::string path() const = 0;
    //! Headers of the request.
    [[nodiscard]] virtual httplib::Headers
    headers(std::string const& p_key) const = 0;
    //! The body of a request.
    [[nodiscard]] virtual Json body(LlmSpec const& p_spec,
                                    Request const& p_request) const = 0;
    //! The reply in a body, or why it cannot be read.
    [[nodiscard]] virtual Result<Reply> read(LlmSpec const& p_spec,
                                             Json const& p_body) const = 0;
};

// ****************************************************************************
//! The OpenAI chat format: OpenAI, Ollama, llama.cpp server, vLLM.
// ****************************************************************************
class OpenAiFormat final: public ApiFormat
{
public:

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::string path() const override
    {
        return "/chat/completions";
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] httplib::Headers
    headers(std::string const& p_key) const override
    {
        httplib::Headers result;
        if (!p_key.empty())
        {
            result.emplace("Authorization", "Bearer " + p_key);
        }
        return result;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Json body(LlmSpec const& p_spec,
                            Request const& p_request) const override
    {
        static constexpr char const* ROLES[] = { "system",
                                                 "user",
                                                 "assistant" };
        Json messages = Json::array();
        for (Message const& message : p_request.messages)
        {
            messages.push_back(
                { { "role", ROLES[static_cast<int>(message.role)] },
                  { "content", message.text } });
        }
        Json tools = Json::array();
        auto add = [&tools](ToolSpec const& p_tool)
        {
            tools.push_back({ { "type", "function" },
                              { "function",
                                { { "name", p_tool.name },
                                  { "description", p_tool.description },
                                  { "parameters", schemaOf(p_tool) } } } });
        };
        Json result{ { "model", p_spec.model }, { "messages", messages } };
        if (p_request.answer_shape)
        {
            add(*p_request.answer_shape);
            result["tool_choice"] = {
                { "type", "function" },
                { "function", { { "name", p_request.answer_shape->name } } }
            };
        }
        else
        {
            for (ToolSpec const& tool : p_request.tools)
            {
                add(tool);
            }
        }
        if (!tools.empty())
        {
            result["tools"] = std::move(tools);
        }
        // The models of OpenAI that think refuse max_tokens.
        bool const openai =
            p_spec.url.find("api.openai.com") != std::string::npos;
        result[openai ? "max_completion_tokens" : "max_tokens"] =
            p_spec.max_tokens;
        if (p_spec.temperature)
        {
            result["temperature"] = *p_spec.temperature;
        }
        return result;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Result<Reply> read(LlmSpec const& p_spec,
                                     Json const& p_body) const override
    {
        if (!p_body.contains("choices") || p_body["choices"].empty())
        {
            return failure("no choice in the reply");
        }
        Json const& choice = p_body["choices"][0];
        Json const& message = choice.value("message", Json::object());
        Reply reply;
        if (message.contains("content") && message["content"].is_string())
        {
            reply.text = withoutThinking(message["content"].get<std::string>());
        }
        for (Json const& call : message.value("tool_calls", Json::array()))
        {
            Json const& function = call.value("function", Json::object());
            reply.calls.push_back(
                { function.value("name", ""),
                  argsOf(function.value("arguments", Json::object())) });
        }
        if (reply.calls.empty())
        {
            reply.calls = callsInText(reply.text);
            reply.text = withoutThinking(reply.text);
        }
        if (reply.calls.empty() && reply.text.empty() &&
            choice.value("finish_reason", "") == "length")
        {
            return failure("no answer within max_tokens (" +
                           std::to_string(p_spec.max_tokens) +
                           "): a thinking model needs more");
        }
        return reply;
    }
};

// ****************************************************************************
//! The Messages API of Anthropic (Claude).
// ****************************************************************************
class AnthropicFormat final: public ApiFormat
{
public:

    // -----------------------------------------------------------------------------
    [[nodiscard]] std::string path() const override
    {
        return "/messages";
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] httplib::Headers
    headers(std::string const& p_key) const override
    {
        return { { "x-api-key", p_key },
                 { "anthropic-version", "2026-10-21" },
                 // When a request is refused, another model answers it.
                 { "anthropic-beta", "server-side-fallback-2026-07-01" } };
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Json body(LlmSpec const& p_spec,
                            Request const& p_request) const override
    {
        // The system messages go first, apart; the others alternate, from
        // the person.
        std::string system;
        Json messages = Json::array();
        for (Message const& message : p_request.messages)
        {
            if (message.role == Message::Role::System)
            {
                system += (system.empty() ? "" : "\n\n") + message.text;
                continue;
            }
            std::string const role =
                message.role == Message::Role::User ? "user" : "assistant";
            if (messages.empty() && role != "user")
            {
                messages.push_back(
                    { { "role", "user" }, { "content", "..." } });
            }
            if (!messages.empty() && messages.back()["role"] == role)
            {
                messages.back()["content"] =
                    messages.back()["content"].get<std::string>() + "\n\n" +
                    message.text;
                continue;
            }
            messages.push_back(
                { { "role", role }, { "content", message.text } });
        }
        Json tools = Json::array();
        auto add = [&tools](ToolSpec const& p_tool)
        {
            tools.push_back({ { "name", p_tool.name },
                              { "description", p_tool.description },
                              { "input_schema", schemaOf(p_tool) } });
        };
        if (p_request.answer_shape)
        {
            // A forced tool choice is refused: the instruction asks for it.
            add(*p_request.answer_shape);
            system += "\n\nAnswer only by calling the tool " +
                      p_request.answer_shape->name + ".";
        }
        else
        {
            for (ToolSpec const& tool : p_request.tools)
            {
                add(tool);
            }
        }
        Json result{ { "model", p_spec.model },
                     { "max_tokens", p_spec.max_tokens },
                     { "messages", messages },
                     { "fallbacks", "default" },
                     // A short dialog: little thinking, fast replies.
                     { "output_config", { { "effort", "low" } } } };
        if (!system.empty())
        {
            result["system"] = system;
        }
        if (!tools.empty())
        {
            result["tools"] = std::move(tools);
        }
        return result;
    }

    // -----------------------------------------------------------------------------
    [[nodiscard]] Result<Reply> read(LlmSpec const& /*p_spec*/,
                                     Json const& p_body) const override
    {
        if (p_body.value("stop_reason", "") == "refusal")
        {
            return failure("the model refused");
        }
        Reply reply;
        for (Json const& block : p_body.value("content", Json::array()))
        {
            std::string const type = block.value("type", "");
            if (type == "text")
            {
                reply.text += block.value("text", "");
            }
            else if (type == "tool_use")
            {
                reply.calls.push_back(
                    { block.value("name", ""),
                      argsOf(block.value("input", Json::object())) });
            }
        }
        reply.text = withoutThinking(reply.text);
        return reply;
    }
};

// ****************************************************************************
//! A model behind an HTTP API, with one worker thread.
//!
//! Why a thread: a reply takes from one second (Claude) to a minute (a
//! thinking model on a laptop); the mission keeps stepping meanwhile (the
//! skill Reply runs). The destructor stops a request in progress, then
//! joins the thread.
// ****************************************************************************
class HttpLanguageModel final: public LanguageModel, private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! @param p_spec The model (provider, address, name, key variable).
    //! @param p_key The key; empty for a local model.
    //! @param p_format The API spoken.
    // -------------------------------------------------------------------------
    HttpLanguageModel(LlmSpec p_spec,
                      std::string p_key,
                      std::unique_ptr<ApiFormat> p_format)
        : m_spec(std::move(p_spec)),
          m_key(std::move(p_key)),
          m_format(std::move(p_format))
    {
        // "http://localhost:11434/v1": the host, then the path prefix.
        std::size_t const scheme = m_spec.url.find("://");
        std::size_t const path = m_spec.url.find(
            '/', scheme == std::string::npos ? 0U : scheme + 3U);
        m_host = m_spec.url.substr(0U, path);
        m_prefix =
            path == std::string::npos ? std::string{} : m_spec.url.substr(path);
        while (!m_prefix.empty() && m_prefix.back() == '/')
        {
            m_prefix.pop_back();
        }
        char const* const trace = std::getenv("ROBOTIK_LLM_TRACE");
        m_trace = trace != nullptr && *trace != '\0';
        m_ready = !m_spec.warm_up;
        // Last: the thread sees every member built.
        m_worker = std::thread([this] { work(); });
    }

    // -----------------------------------------------------------------------------
    ~HttpLanguageModel() override
    {
        {
            std::lock_guard<std::mutex> const lock(m_mutex);
            m_stopping = true;
            if (m_client != nullptr)
            {
                m_client->stop(); // The request in progress ends now.
            }
        }
        m_changed.notify_all();
        m_worker.join();
    }

    // -------------------------------------------------------------------------
    Ticket submit(Request p_request) override
    {
        std::lock_guard<std::mutex> const lock(m_mutex);
        Ticket const ticket = ++m_last;
        m_queue.emplace_back(ticket, std::move(p_request));
        m_changed.notify_all();
        return ticket;
    }

    // -------------------------------------------------------------------------
    std::optional<Result<Reply>> poll(Ticket p_ticket) override
    {
        std::lock_guard<std::mutex> const lock(m_mutex);
        auto const found = m_done.find(p_ticket);
        if (found != m_done.end())
        {
            Result<Reply> reply = std::move(found->second);
            m_done.erase(found);
            return reply;
        }
        if (p_ticket == m_current || queued(p_ticket))
        {
            return std::nullopt;
        }
        // Taken, cancelled or never given: no reply will come.
        return Result<Reply>(failure(getName() +
                                     ": no request with the ticket " +
                                     std::to_string(p_ticket)));
    }

    // -------------------------------------------------------------------------
    void cancel(Ticket p_ticket) override
    {
        std::lock_guard<std::mutex> const lock(m_mutex);
        m_done.erase(p_ticket);
        std::erase_if(m_queue,
                      [p_ticket](std::pair<Ticket, Request> const& p_job) noexcept
                      { return p_job.first == p_ticket; });
        if (p_ticket != 0U && p_ticket == m_current)
        {
            // The worker drops its reply; the request in progress ends now,
            // so that the next one does not wait behind it.
            m_current_cancelled = true;
            if (m_client != nullptr)
            {
                m_client->stop();
            }
        }
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] std::string getName() const override
    {
        return m_spec.provider + ":" + m_spec.model;
    }

    // -------------------------------------------------------------------------
    [[nodiscard]] bool isReady() const override
    {
        return m_ready;
    }

private:

    // -------------------------------------------------------------------------
    //! Sends the requests in order until the model is destroyed.
    void work()
    {
        if (m_spec.warm_up)
        {
            warmUp();
        }
        for (;;)
        {
            std::pair<Ticket, Request> job;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_changed.wait(
                    lock, [this] { return m_stopping || !m_queue.empty(); });
                if (m_stopping)
                {
                    return;
                }
                job = std::move(m_queue.front());
                m_queue.pop_front();
                m_current = job.first;
                m_current_cancelled = false;
            }
            Result<Reply> reply = exchange(job.second);
            // A thinking model sometimes stops after its thinking, with
            // neither words nor call: ask again once.
            if (reply && reply.value().text.empty() &&
                reply.value().calls.empty() && !isCurrentCancelled())
            {
                reply = exchange(job.second);
            }
            bool cancelled = false;
            {
                std::lock_guard<std::mutex> const lock(m_mutex);
                cancelled = m_current_cancelled;
                m_current = 0U;
                m_current_cancelled = false;
                if (!cancelled)
                {
                    m_done.insert_or_assign(job.first, reply);
                }
            }
            // A cancelled reply belongs to a run that ended: not recorded.
            if (!cancelled && reply && !m_spec.record.empty())
            {
                record(job.second, reply.value());
            }
            m_changed.notify_all();
        }
    }

    // -------------------------------------------------------------------------
    //! @return True when @p p_ticket waits in the queue (under m_mutex).
    [[nodiscard]] bool queued(Ticket p_ticket) const
    {
        return std::any_of(m_queue.begin(),
                           m_queue.end(),
                           [p_ticket](std::pair<Ticket, Request> const& p_job)
                           { return p_job.first == p_ticket; });
    }

    // -------------------------------------------------------------------------
    //! @return True when the request in progress was cancelled.
    [[nodiscard]] bool isCurrentCancelled()
    {
        std::lock_guard<std::mutex> const lock(m_mutex);
        return m_current_cancelled;
    }

    // -------------------------------------------------------------------------
    //! Loads the model with a request of one token (@c LlmSpec::warm_up).
    //! A failure is only told: the first real request gives the error to
    //! the dialog, which says it to the person.
    void warmUp()
    {
        LlmSpec one = m_spec;
        one.max_tokens = 1U;
        Request request;
        request.messages.push_back({ Message::Role::User, "Say OK." });
        Result<Reply> const reply = exchange(request, one);
        if (!reply && m_trace)
        {
            std::cerr << "[llm] " << getName() << ": warm up: " << reply.error()
                      << '\n';
        }
        m_ready = true;
    }

    // -------------------------------------------------------------------------
    //! One request and its reply.
    Result<Reply> exchange(Request const& p_request)
    {
        return exchange(p_request, m_spec);
    }

    // -------------------------------------------------------------------------
    //! One request and its reply, with the settings @p p_spec.
    Result<Reply> exchange(Request const& p_request, LlmSpec const& p_spec)
    {
        httplib::Client client(m_host);
        auto const seconds = static_cast<time_t>(p_spec.timeout.value());
        client.set_connection_timeout(seconds);
        client.set_read_timeout(seconds);
        client.set_write_timeout(seconds);
        {
            std::lock_guard<std::mutex> const lock(m_mutex);
            if (m_stopping)
            {
                return failure(getName() + ": stopped");
            }
            m_client = &client;
        }
        std::string const text = m_format->body(p_spec, p_request).dump();
        if (m_trace)
        {
            std::cerr << "[llm] " << getName() << " <= " << text << '\n';
        }
        httplib::Result const answer = client.Post(m_prefix + m_format->path(),
                                                   m_format->headers(m_key),
                                                   text,
                                                   "application/json");
        {
            std::lock_guard<std::mutex> const lock(m_mutex);
            m_client = nullptr;
        }
        if (!answer)
        {
            return failure(getName() + ": no answer from " + m_spec.url + " (" +
                           httplib::to_string(answer.error()) + ")");
        }
        if (m_trace)
        {
            std::cerr << "[llm] " << getName() << " => " << answer->body
                      << '\n';
        }
        Json const json = Json::parse(answer->body, nullptr, false);
        if (answer->status != 200)
        {
            std::string why = answer->body;
            if (json.is_object() && json.contains("error"))
            {
                Json const& error = json["error"];
                why = error.is_object() ? error.value("message", error.dump())
                                        : error.dump();
            }
            return failure(getName() + ": HTTP " +
                           std::to_string(answer->status) + ": " + why);
        }
        if (json.is_discarded())
        {
            return failure(getName() + ": the reply is not JSON");
        }
        ROBOTIK_TRY_LET(reply, within(getName(), m_format->read(p_spec, json)));
        return reply;
    }

    // -------------------------------------------------------------------------
    //! Adds the exchange to the script file @c LlmSpec::record: the scripted
    //! model plays it again without network. A classification and an
    //! extraction of the same sentence share one exchange.
    void record(Request const& p_request, Reply const& p_reply)
    {
        std::string heard;
        for (Message const& message : p_request.messages)
        {
            if (message.role == Message::Role::User)
            {
                heard = message.text;
            }
        }
        if (heard.empty())
        {
            return;
        }
        auto found = std::find_if(
            m_recorded.begin(),
            m_recorded.end(),
            [&heard](ScriptedLanguageModel::Exchange const& p_exchange)
            { return p_exchange.heard == heard; });
        if (found == m_recorded.end())
        {
            m_recorded.push_back({ heard });
            found = std::prev(m_recorded.end());
        }
        for (ToolCall const& call : p_reply.calls)
        {
            if (call.name == CLASSIFY_REPLY_TOOL)
            {
                auto const unknown = call.args.find("does_not_know");
                found->does_not_know =
                    unknown != call.args.end() && unknown->second == "true";
            }
            else if (!p_request.answer_shape)
            {
                found->call = call.name;
                found->args = call.args;
            }
        }
        if (!p_request.answer_shape && p_reply.calls.empty())
        {
            found->say = p_reply.text;
        }
        std::ofstream file(m_spec.record);
        file << "# Recorded from " << getName() << ": play it again with "
             << "the scripted model.\nexchanges:\n";
        for (ScriptedLanguageModel::Exchange const& exchange : m_recorded)
        {
            file << "  - heard: " << Json(exchange.heard).dump() << '\n';
            if (!exchange.call.empty())
            {
                file << "    call: " << exchange.call << '\n';
                if (!exchange.args.empty())
                {
                    file << "    args: " << Json(exchange.args).dump() << '\n';
                }
            }
            if (!exchange.say.empty())
            {
                file << "    say: " << Json(exchange.say).dump() << '\n';
            }
            if (exchange.does_not_know)
            {
                file << "    does_not_know: true\n";
            }
        }
    }

    LlmSpec m_spec;                      //!< The model.
    std::string m_key;                   //!< The key; empty for a local model.
    std::unique_ptr<ApiFormat> m_format; //!< The API spoken.
    std::string m_host;                  //!< "http://localhost:11434".
    std::string m_prefix;                //!< "/v1".
    //! ROBOTIK_LLM_TRACE set: each request and reply on the error stream.
    bool m_trace = false;
    //! False while the worker loads the model (@c LlmSpec::warm_up).
    std::atomic<bool> m_ready{ true };
    std::mutex m_mutex;
    std::condition_variable m_changed;
    std::deque<std::pair<Ticket, Request>> m_queue;
    std::map<Ticket, Result<Reply>> m_done;
    Ticket m_last = 0U;
    //! The ticket of the request in progress; 0: none (under m_mutex).
    Ticket m_current = 0U;
    //! The request in progress was cancelled: its reply is dropped.
    bool m_current_cancelled = false;
    bool m_stopping = false;
    //! The client of the request in progress, to stop it (under m_mutex).
    httplib::Client* m_client = nullptr;
    //! The exchanges written to @c LlmSpec::record (worker thread only).
    std::vector<ScriptedLanguageModel::Exchange> m_recorded;
    //! Declared last: built after, stopped before the members it reads.
    std::thread m_worker;
};

} // namespace

// ----------------------------------------------------------------------------
//! The model of a spec of the provider openai or anthropic, or why it
//! cannot be made: no key in the environment, no model, no address.
static Result<std::unique_ptr<LanguageModel>>
openHttpModel(LlmSpec const& p_spec)
{
    std::string key;
    if (!p_spec.api_key_env.empty())
    {
        char const* const value = std::getenv(p_spec.api_key_env.c_str());
        if (value == nullptr || *value == '\0')
        {
            return failure(p_spec.file.string() +
                           ": set the key in "
                           "the environment variable " +
                           p_spec.api_key_env);
        }
        key = value;
    }
    if (p_spec.model.empty())
    {
        return failure(p_spec.file.string() + ": llm.model is empty");
    }
    LlmSpec spec = p_spec;
    std::unique_ptr<ApiFormat> format;
    if (p_spec.provider == ANTHROPIC_PROVIDER)
    {
        if (spec.url.empty())
        {
            spec.url = "https://api.anthropic.com/v1";
        }
        format = std::make_unique<AnthropicFormat>();
    }
    else
    {
        if (spec.url.empty())
        {
            return failure(p_spec.file.string() + ": llm.url is empty");
        }
        format = std::make_unique<OpenAiFormat>();
    }
    return std::unique_ptr<LanguageModel>(std::make_unique<HttpLanguageModel>(
        std::move(spec), std::move(key), std::move(format)));
}

// -----------------------------------------------------------------------------
void addHttpLanguageModels()
{
    // Once per program, whoever calls it first (robotik-sim calls it, then
    // its --headless run calls it again).
    static std::once_flag s_added;
    std::call_once(s_added,
                   []
                   {
                       addLanguageModelProvider(std::string(OPENAI_PROVIDER),
                                                openHttpModel);
                       addLanguageModelProvider(std::string(ANTHROPIC_PROVIDER),
                                                openHttpModel);
                   });
}

} // namespace robotik
