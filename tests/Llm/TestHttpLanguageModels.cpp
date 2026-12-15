// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The language models over HTTP (robotik-llm-http) against a fake server of
// the OpenAI chat format on this computer: a reply, a tool call, a request
// cancelled while the server thinks, a key missing.

#include "main.hpp"

#include "HttpLanguageModels.hpp"
#include "RobotIK/Autonomy/Dialog/LanguageModel.hpp"

#include <httplib.h>

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

namespace
{

using robotik::LanguageModel;

// ****************************************************************************
//! A server of the OpenAI chat format on 127.0.0.1. "slow" waits until the
//! test releases it; "call" answers with a tool call; else words.
// ****************************************************************************
class FakeServer
{
public:

    FakeServer()
    {
        m_server.Post("/v1/chat/completions",
                      [this](httplib::Request const& p_request, httplib::Response& p_response)
                      { answer(p_request, p_response); });
        m_port = m_server.bind_to_any_port("127.0.0.1");
        m_thread = std::thread([this] { m_server.listen_after_bind(); });
        m_server.wait_until_ready();
    }

    ~FakeServer()
    {
        release();
        m_server.stop();
        m_thread.join();
    }

    //! The address to write in llm.url.
    [[nodiscard]] std::string url() const
    {
        return "http://127.0.0.1:" + std::to_string(m_port) + "/v1";
    }

    //! Waits until the slow request is received.
    bool waitSlow()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        return m_changed.wait_for(lock, std::chrono::seconds(5), [this] { return m_slow_received; });
    }

    //! Lets the slow request answer.
    void release()
    {
        {
            std::lock_guard<std::mutex> const lock(m_mutex);
            m_released = true;
        }
        m_changed.notify_all();
    }

private:

    void answer(httplib::Request const& p_request, httplib::Response& p_response)
    {
        std::string message = R"({"role":"assistant","content":"Bonjour"})";
        if (p_request.body.find("slow") != std::string::npos)
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_slow_received = true;
            m_changed.notify_all();
            m_changed.wait_for(lock, std::chrono::seconds(5), [this] { return m_released; });
            message = R"({"role":"assistant","content":"Too late"})";
        }
        else if (p_request.body.find("call") != std::string::npos)
        {
            message = R"({"role":"assistant","content":null,"tool_calls":[)"
                      R"({"function":{"name":"home","arguments":"{\"speed\": 2}"}}]})";
        }
        p_response.set_content(R"({"choices":[{"finish_reason":"stop","message":)" + message +
                                   "}]}",
                               "application/json");
    }

    httplib::Server m_server;
    int m_port = 0;
    std::thread m_thread;
    std::mutex m_mutex;
    std::condition_variable m_changed;
    bool m_slow_received = false;
    bool m_released = false;
};

// -----------------------------------------------------------------------------
//! A request of one sentence of a person.
LanguageModel::Request heard(std::string p_text)
{
    LanguageModel::Request request;
    request.messages.push_back({ LanguageModel::Message::Role::User, std::move(p_text) });
    return request;
}

// -----------------------------------------------------------------------------
//! Polls until the reply comes, at most five seconds of wall time.
std::optional<robotik::Result<LanguageModel::Reply>> waitReply(LanguageModel& p_model,
                                                               LanguageModel::Ticket p_ticket)
{
    auto const end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < end)
    {
        if (auto reply = p_model.poll(p_ticket))
        {
            return reply;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return std::nullopt;
}

// -----------------------------------------------------------------------------
//! The model of the fake server, through the provider of the program.
std::unique_ptr<LanguageModel> openFake(FakeServer const& p_server)
{
    robotik::addHttpLanguageModels();
    robotik::addHttpLanguageModels(); // a second call does nothing
    robotik::LlmSpec spec;
    spec.provider = "openai";
    spec.url = p_server.url();
    spec.model = "tiny";
    spec.warm_up = false;
    spec.timeout = robotik::Seconds(10.0);
    return robotik::require(robotik::openLanguageModel(spec));
}

} // namespace

// -----------------------------------------------------------------------------
TEST(HttpLanguageModels, AnswersInWordsAndWithTools)
{
    FakeServer server;
    std::unique_ptr<LanguageModel> model = openFake(server);
    EXPECT_EQ(model->getName(), "openai:tiny");
    EXPECT_FALSE(model->isInstant());

    auto reply = waitReply(*model, model->submit(heard("hello")));
    ASSERT_TRUE(reply.has_value()) << "no reply within 5 s";
    ASSERT_TRUE(*reply) << reply->error();
    EXPECT_EQ(reply->value().text, "Bonjour");

    reply = waitReply(*model, model->submit(heard("call")));
    ASSERT_TRUE(reply.has_value() && *reply);
    ASSERT_EQ(reply->value().calls.size(), 1U);
    EXPECT_EQ(reply->value().calls.front().name, "home");
    EXPECT_EQ(reply->value().calls.front().args.at("speed"), "2");
}

// -----------------------------------------------------------------------------
TEST(HttpLanguageModels, ACancelledRequestNeverAnswersNorDelaysTheNext)
{
    FakeServer server;
    std::unique_ptr<LanguageModel> model = openFake(server);

    // A request in progress: the server thinks until released.
    LanguageModel::Ticket const slow = model->submit(heard("slow"));
    ASSERT_TRUE(server.waitSlow());
    // A request in the queue behind it.
    LanguageModel::Ticket const queued = model->submit(heard("hello"));
    model->cancel(queued);
    model->cancel(slow);

    // The next request is not held by the slow one (still not released).
    auto const start = std::chrono::steady_clock::now();
    auto reply = waitReply(*model, model->submit(heard("hello again")));
    ASSERT_TRUE(reply.has_value() && *reply);
    EXPECT_EQ(reply->value().text, "Bonjour");
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(3));

    // Neither cancelled ticket gives a reply, ever.
    for (LanguageModel::Ticket const ticket : { slow, queued })
    {
        auto const late = model->poll(ticket);
        ASSERT_TRUE(late.has_value());
        EXPECT_FALSE(*late);
    }
}

// -----------------------------------------------------------------------------
TEST(HttpLanguageModels, AMissingKeyIsAnError)
{
    robotik::addHttpLanguageModels();
    robotik::LlmSpec spec;
    spec.provider = "anthropic";
    spec.model = "claude-opus-5-5";
    spec.api_key_env = "ROBOTIK_TEST_NO_SUCH_KEY";
    spec.file = "claude.llm.yaml";
    auto const opened = robotik::openLanguageModel(spec);
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("ROBOTIK_TEST_NO_SUCH_KEY"), std::string::npos)
        << opened.error();
    EXPECT_TRUE(robotik::hasLanguageModelProvider("openai"));
    EXPECT_TRUE(robotik::hasLanguageModelProvider("scripted"));
}
