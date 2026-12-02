// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PeopleDetectors.hpp"
#include "ReceptionSkills.hpp"

#include "RobotIK/Autonomy/Perception/PersonTracker.hpp"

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
        // The eyes on the camera images (the simulator renders them; headless
        // there is none and the scenario asks for the truth instead).
        robotik::AssetResolver const& assets = p_mission.cell().getDesc().assets;
        auto model = [&assets](char const* p_key)
        { return robotik::require(assets.resolveModel(std::string("robotik.reception.") + p_key)); };
        robotik::PerceptionPipeline& eyes = p_mission.perception();
        eyes.add<reception::YoloxPersons>(model("person_detector"),
                                          reception::YoloxPersons::Settings{});
        eyes.add<robotik::DepthEstimator>(3);
        m_tracker = &eyes.add<robotik::PersonTracker>();
        m_faces = &eyes.add<reception::FaceIdentity>(
            model("face_detector"), model("face_embedder"), reception::FaceIdentity::Settings{});

        reception::registerNodes(
            p_mission.factory(), { "greeted", "answered" }, p_mission.cell().robot(),
            p_mission.worldModel(),
            [&p_mission] { return p_mission.time(); }, m_attention);
    }

    /// A new run: nobody attended to.
    void reset(robotik::Mission& /*p_mission*/, robotik::Seed /*p_seed*/) override
    {
        m_attention = {};
        if (m_faces != nullptr)
        {
            m_faces->reset();
            m_tracker->reset();
        }
    }

    /// People the robot registered, read from the story.
    void measure(robotik::Mission const& p_mission, robotik::Metrics& p_metrics) const override
    {
        p_metrics.set("reception.registered",
                      p_mission.requireQuery("story_var", { "registered" }).value_or(0.0));
        // Gaze error: the angle, on the floor plane, between where the head
        // looks and the true person nearest to the person attended to (the
        // belief may be named person_3: the truth says who it is).
        double gaze = 0.0;
        robotik::WorldPerson const* belief =
            p_mission.worldModel().findPerson(m_attention.person);
        if (belief != nullptr)
        {
            robotik::Vector3 const believed = p_mission.beliefFrame() * belief->position;
            std::string actor;
            double nearest = 1.0;
            for (robotik::EntityDesc const& entity : p_mission.cell().getDesc().entities)
            {
                if (entity.type != robotik::EntityDesc::Type::Actor ||
                    p_mission.requireQuery("shown", { entity.id }).value_or(0.0) <= 0.0)
                {
                    continue;
                }
                robotik::Vector3 const at = p_mission.cell().requirePose(entity.id).position;
                double const d = std::hypot(at.x - believed.x, at.y - believed.y);
                if (d < nearest)
                {
                    nearest = d;
                    actor = entity.id;
                }
            }
            if (!actor.empty())
            {
                robotik::Robot const& robot = p_mission.cell().robot();
                robotik::Pose const head =
                    robot.getBase().pose * robot.requireFramePose("head_pitch_link");
                robotik::Vector3 const forward =
                    head * robotik::Vector3(1.0, 0.0, 0.0) - head.position;
                robotik::Vector3 const to =
                    p_mission.cell().requirePose(actor).position - head.position;
                gaze = std::abs(std::remainder(
                    std::atan2(to.y, to.x) - std::atan2(forward.y, forward.x),
                    2.0 * std::numbers::pi));
            }
        }
        p_metrics.set("reception.gaze_error", gaze);
    }

private:

    /// The person the robot attends to.
    reception::Attention m_attention;
    /// The faces it told apart (a stage of the perception of the mission).
    reception::FaceIdentity* m_faces = nullptr;
    /// The tracks of the people (a stage of the perception of the mission).
    robotik::PersonTracker* m_tracker = nullptr;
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
