// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "ReceptionSkills.hpp"

#include "RobotIK/Robot/Robot.hpp"

#include <cmath>
#include <numbers>

#include "RobotIK/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Mission/Mission.hpp"
#include "RobotIK/Mission/ScenarioLogic.hpp"

// ****************************************************************************
/// The hall of a reception robot. The people are moved by the story of the
/// scenario, not by this code. The logic gives the robot its skills (look
/// at a person, say a sentence) and the nodes of its tree (choose whom to
/// attend to, remember what it did); the tree of the scenario says when.
/// The logic also publishes what a test of the robot judges.
// ****************************************************************************
class ReceptionLogic final: public robotik::ScenarioLogic
{
public:

    /// The skills and the nodes. The sentences come from the parameters of
    /// the scenario: one skill Say(id) per sentence.
    void setup(robotik::Mission& p_mission, robotik::SceneView* /*p_view*/) override
    {
        robotik::ResourceManager const& resources = p_mission.cell().robot().getResources();
        robotik::SkillScheduler& skills = p_mission.skills();
        robotik::SkillSpec look;
        look.name = "LookAt";
        look.resources = { resources.require("head") };
        skills.add<reception::LookAtSkill>(look, m_attention,
                                           reception::LookAtSkill::Settings{});
        robotik::ConfigNode const& sentences = p_mission.getSpec().parameters.at("sentences");
        for (auto const& [id, text] : sentences.entries())
        {
            robotik::SkillSpec say;
            say.name = "Say(" + id + ")";
            say.resources = { resources.require("voice") };
            say.priority = 10;
            skills.add<reception::SaySkill>(say, m_attention, id, text.scalar());
        }
        reception::registerNodes(
            p_mission.factory(), { "greeted", "answered" }, p_mission.cell().robot(),
            p_mission.worldModel(),
            [&p_mission] { return p_mission.time(); }, m_attention);
    }

    /// A new run: nobody attended to.
    void reset(robotik::Mission& /*p_mission*/, robotik::Seed /*p_seed*/) override
    {
        m_attention = {};
    }

    /// People the robot registered, read from the story.
    void measure(robotik::Mission const& p_mission, robotik::Metrics& p_metrics) const override
    {
        p_metrics.set("reception.registered",
                      p_mission.requireQuery("story_var", { "registered" }).value_or(0.0));
        // Gaze error: the angle, on the floor plane, between where the head
        // looks and where the person attended to truly is (truth: a metric).
        double gaze = 0.0;
        if (!m_attention.person.empty() &&
            p_mission.requireQuery("shown", { m_attention.person }).value_or(0.0) > 0.0)
        {
            robotik::Robot const& robot = p_mission.cell().robot();
            robotik::Pose const head =
                robot.getBase().pose * robot.requireFramePose("head_pitch_link");
            robotik::Vector3 const forward =
                head * robotik::Vector3(1.0, 0.0, 0.0) - head.position;
            robotik::Vector3 const to =
                p_mission.cell().requirePose(m_attention.person).position - head.position;
            gaze = std::abs(std::remainder(
                std::atan2(to.y, to.x) - std::atan2(forward.y, forward.x),
                2.0 * std::numbers::pi));
        }
        p_metrics.set("reception.gaze_error", gaze);
    }

private:

    /// The person the robot attends to.
    reception::Attention m_attention;
};

// ****************************************************************************
/// The plugin: one scenario logic per scenario of plugin.yaml.
// ****************************************************************************
class ReceptionPlugin final: public robotik::ScenarioPlugin
{
public:

    /// The id must match plugin.id in plugin.yaml.
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.reception" };
    }

    ReceptionPlugin()
        : ScenarioPlugin({ { "welcome", robotik::logic<ReceptionLogic>() } })
    {
    }
};

ROBOTIK_EXPORT_PLUGIN(ReceptionPlugin)
