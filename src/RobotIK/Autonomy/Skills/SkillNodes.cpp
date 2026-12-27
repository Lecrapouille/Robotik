// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"

#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"

#include <map>
#include <memory>
#include <string_view>
#include <utility>

namespace robotik
{

// -----------------------------------------------------------------------------
std::optional<std::string>
replaceKeys(std::string const& p_text,
            std::function<std::optional<std::string>(std::string const&)> const&
                p_value)
{
    std::string out;
    std::size_t at = 0;
    while (true)
    {
        std::size_t const open = p_text.find("${", at);
        if (open == std::string::npos)
        {
            out.append(p_text, at, std::string::npos);
            return out;
        }
        std::size_t const close = p_text.find('}', open);
        if (close == std::string::npos)
        {
            out.append(p_text, at, std::string::npos);
            return out;
        }
        std::optional<std::string> const value =
            p_value(p_text.substr(open + 2U, close - open - 2U));
        if (!value)
        {
            return std::nullopt;
        }
        out.append(p_text, at, open - at);
        out += *value;
        at = close + 1U;
    }
}

// ****************************************************************************
//! Request a separate run ticket for this tree node, then follow only that run.
//! Other callers of the same skill have their own tickets. At the end, save
//! "<skill>.state" and "<skill>.reason" in the tree shared memory. The tree can
//! then distinguish failure, cancellation and lost devices. With a pattern,
//! the skill is found again at each start from the keys of the blackboard.
// ****************************************************************************
class SkillLeaf final: public bt::CallbackLeaf
{
public:

    // -----------------------------------------------------------------------------
    SkillLeaf(SkillScheduler& p_scheduler, SkillId p_id)
        : CallbackLeaf([]() noexcept { return bt::Status::FAILURE; }),
          m_scheduler(p_scheduler),
          m_id(p_id)
    {
    }

    // -----------------------------------------------------------------------------
    //! @param p_pattern A name with keys: @c Detect(${object}).
    SkillLeaf(SkillScheduler& p_scheduler, std::string p_pattern)
        : CallbackLeaf([]() noexcept { return bt::Status::FAILURE; }),
          m_scheduler(p_scheduler),
          m_pattern(std::move(p_pattern))
    {
    }

    // -----------------------------------------------------------------------------
    void fillConfig(bt::NodeConfig& p_config) const override
    {
        SkillLeaf* self = const_cast<SkillLeaf*>(this);
        p_config.callback = [self]() { return self->onTick(); };
        p_config.on_reset = [self]() { self->onHalt(); };
    }

private:

    // -----------------------------------------------------------------------------
    //! Asks for the run, then answers its state.
    bt::Status onTick()
    {
        if (m_run == NO_RUN)
        {
            if (!m_pattern.empty() && !choose())
            {
                return bt::Status::FAILURE;
            }
            m_run = m_scheduler.request(m_id);
            return bt::Status::RUNNING;
        }
        SkillState const state = m_scheduler.state(m_run);
        switch (state)
        {
            case SkillState::Idle:
            case SkillState::Waiting:
            case SkillState::Running:
            case SkillState::Stopping:
                return bt::Status::RUNNING;
            case SkillState::Succeeded:
            case SkillState::Failed:
            case SkillState::Cancelled:
                break;
        }
        tell(state, m_scheduler.reason(m_run), m_scheduler.failure(m_run));
        m_run = NO_RUN;
        return state == SkillState::Succeeded ? bt::Status::SUCCESS
                                              : bt::Status::FAILURE;
    }

    // -----------------------------------------------------------------------------
    //! Finds the skill that the keys name now.
    //! @return False when there is none; the blackboard then tells why.
    bool choose()
    {
        bt::Blackboard::Ptr const board = blackboard();
        std::string missing;
        std::optional<std::string> const skill = replaceKeys(
            m_pattern,
            [&](std::string const& p_key) -> std::optional<std::string>
            {
                std::optional<std::string> value =
                    board ? board->get<std::string>(p_key) : std::nullopt;
                if (!value)
                {
                    missing = p_key;
                }
                return value;
            });
        m_id = skill ? m_scheduler.obtain(*skill) : NO_SKILL;
        if (m_id != NO_SKILL)
        {
            return true;
        }
        if (board)
        {
            board->set(m_pattern + ".failure",
                       skill ? "no skill " + *skill
                             : "no value for " + missing);
        }
        return false;
    }

    // -----------------------------------------------------------------------------
    //! The tree moves on: cancels this node's run only.
    void onHalt()
    {
        if (m_run != NO_RUN)
        {
            m_scheduler.cancel(m_run);
            m_run = NO_RUN;
        }
    }

    // -----------------------------------------------------------------------------
    //! Save the run state, stop reason and skill failure code in the tree
    //! shared memory. The code is empty unless the skill itself reported
    //! failure.
    void tell(SkillState p_state,
              SkillReason p_reason,
              SkillFailure const& p_failure) const
    {
        if (bt::Blackboard::Ptr const board = blackboard())
        {
            std::string const& skill = m_scheduler.name(m_id);
            board->set(skill + ".state",
                       std::string(robotik::toString(p_state)));
            board->set(skill + ".reason",
                       std::string(robotik::toString(p_reason)));
            board->set(skill + ".failure", p_failure.code);
        }
    }

    SkillScheduler& m_scheduler;
    SkillId m_id = NO_SKILL;
    //! Name with keys, or empty for a fixed skill.
    std::string m_pattern;
    //! Ticket of the run this node asked for, or NO_RUN.
    RunId m_run{};
};

// ****************************************************************************
//! A condition node reads its question from text. Read and prepare the text
//! again only when a value in the tree shared memory changes. Check the
//! prepared condition at each update.
// ****************************************************************************
class TextCondition final: public bt::CallbackLeaf
{
public:

    //! What every node of the same text shares.
    struct Shared
    {
        std::string text;
        ConditionVocabulary vocabulary;
        std::function<Metrics()> metrics;
    };

    // -----------------------------------------------------------------------------
    explicit TextCondition(std::shared_ptr<Shared const> p_shared)
        : CallbackLeaf([]() noexcept { return bt::Status::FAILURE; }),
          m_shared(std::move(p_shared))
    {
    }

    // -----------------------------------------------------------------------------
    void fillConfig(bt::NodeConfig& p_config) const override
    {
        TextCondition* self = const_cast<TextCondition*>(this);
        p_config.callback = [self]() { return self->onTick(); };
    }

private:

    // -----------------------------------------------------------------------------
    bt::Status onTick()
    {
        bt::Blackboard::Ptr const board = blackboard();
        std::optional<std::string> const text = replaceKeys(
            m_shared->text,
            [&board](std::string const& p_key) -> std::optional<std::string>
            { return board ? board->get<std::string>(p_key) : std::nullopt; });
        if (!text)
        {
            return bt::Status::FAILURE;
        }
        auto found = m_compiled.find(*text);
        if (found == m_compiled.end())
        {
            Result<Condition> compiled =
                compileCondition(*text, m_shared->vocabulary);
            if (!compiled)
            {
                return bt::Status::FAILURE;
            }
            found = m_compiled.emplace(*text, compiled.take()).first;
        }
        Evaluation const result =
            robotik::evaluate(found->second, m_shared->metrics());
        return result.known && result.holds ? bt::Status::SUCCESS
                                            : bt::Status::FAILURE;
    }

    std::shared_ptr<Shared const> m_shared;
    //! The text compiled for each value of its keys.
    std::map<std::string, Condition, std::less<>> m_compiled;
};

// -----------------------------------------------------------------------------
Result<void> registerConditions(bt::NodeFactory& p_factory,
                                std::span<std::string const> p_texts,
                                ConditionVocabulary const& p_vocabulary,
                                std::function<Metrics()> p_metrics)
{
    for (std::string const& text : p_texts)
    {
        // Check the text now, with a name in place of each key: the queries
        // on beliefs take any name.
        std::optional<std::string> const sample =
            replaceKeys(text,
                        [](std::string const&) -> std::optional<std::string>
                        { return std::string("_"); });
        Result<Condition> const checked =
            compileCondition(*sample, p_vocabulary);
        if (!checked)
        {
            return failure("condition '" + text + "': " + checked.error());
        }
        auto shared = std::make_shared<TextCondition::Shared const>(
            TextCondition::Shared{ text, p_vocabulary, p_metrics });
        p_factory.registerNode(text,
                               [shared]()
                               { return std::make_unique<TextCondition>(shared); });
    }
    return success();
}

// -----------------------------------------------------------------------------
//! One ticket per tree node: the same skill may appear twice.
static void registerSkill(bt::NodeFactory& p_factory,
                          std::string const& p_name,
                          SkillScheduler& p_scheduler,
                          SkillId p_id)
{
    p_factory.registerNode(
        p_name,
        [&p_scheduler, p_id]()
        { return std::make_unique<SkillLeaf>(p_scheduler, p_id); });
}

// -----------------------------------------------------------------------------
void registerSkills(bt::NodeFactory& p_factory, SkillScheduler& p_scheduler)
{
    for (SkillId id = 0; id < p_scheduler.size(); ++id)
    {
        registerSkill(p_factory, p_scheduler.name(id), p_scheduler, id);
    }
}

// -----------------------------------------------------------------------------
//! Tells whether a name fits a pattern, each key standing for any text.
static bool fits(std::string_view p_pattern, std::string_view p_name)
{
    std::size_t const open = p_pattern.find("${");
    std::size_t const close =
        open == std::string_view::npos ? open : p_pattern.find('}', open);
    if (close == std::string_view::npos)
    {
        return p_pattern == p_name;
    }
    if (!p_name.starts_with(p_pattern.substr(0U, open)))
    {
        return false;
    }
    std::string_view const rest = p_pattern.substr(close + 1U);
    for (std::size_t at = open + 1U; at <= p_name.size(); ++at)
    {
        if (fits(rest, p_name.substr(at)))
        {
            return true;
        }
    }
    return false;
}

// -----------------------------------------------------------------------------
Result<void> registerSkills(bt::NodeFactory& p_factory,
                            SkillScheduler& p_scheduler,
                            std::span<std::string const> p_texts)
{
    for (std::string const& text : p_texts)
    {
        if (text.find("${") == std::string::npos)
        {
            if (SkillId const id = p_scheduler.obtain(text); id != NO_SKILL)
            {
                registerSkill(p_factory, text, p_scheduler, id);
            }
            continue;
        }
        bool found = p_scheduler.serves(text);
        for (SkillId id = 0; id < p_scheduler.size() && !found; ++id)
        {
            found = fits(text, p_scheduler.name(id));
        }
        if (!found)
        {
            return failure("Action '" + text +
                           "': no skill has such a name, whatever its keys");
        }
        p_factory.registerNode(
            text,
            [&p_scheduler, text]()
            { return std::make_unique<SkillLeaf>(p_scheduler, text); });
    }
    return success();
}

} // namespace robotik
