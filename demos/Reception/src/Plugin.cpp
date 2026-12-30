// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "PeopleDetectors.hpp"

#include "ReceptionSkills.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"
#include "onnx/YoloxDetector.hpp"

#include "RobotIK/Autonomy/Perception/PersonTracker.hpp"

#include "RobotIK/Robot/Robot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <numbers>
#include <optional>

#include "RobotIK/Mission/MissionDialog.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Simulation/Package/ScenarioLogic.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

// ****************************************************************************
//! The hall of a reception robot. The people are moved by the story of the
//! scenario, not by this code. The logic gives the robot its skills (look
//! at a person, say a sentence) and the nodes of its tree (choose whom to
//! attend to, remember what it did); the tree of the scenario says when.
//! The logic also publishes what a test of the robot judges.
// ****************************************************************************
class ReceptionScenario final: public robotik::ScenarioLogic
{
public:

    // -----------------------------------------------------------------------------
    //! The skills and the nodes. The sentences come from the parameters of
    //! the scenario: one skill Say(id) per sentence.
    void setup(robotik::Simulation& p_simulation) override
    {
        robotik::ResourceManager const& resources =
            p_simulation.cell().resources();
        robotik::SkillScheduler& skills = p_simulation.mission().skills();
        // Bind devices once. Text-only check-in can run without a microphone.
        auto& robot = p_simulation.cell().robot();
        auto* voice = robot.actuators().findFirst<robotik::Speaker>();
        auto const* ear = robot.sensors().findFirst<robotik::Microphone>();
        robotik::SkillSpec look;
        look.name = "LookAt";
        look.priority = robotik::priority::BACKGROUND;
        look.resources = { resources.require("head") };
        skills.add<reception::LookAtSkill>(look, m_attention,
                                           reception::LookAtSkill::Settings{});
        robotik::ConfigNode const& sentences =
            p_simulation.parameters().at("sentences");
        for (auto const& [id, text] : sentences.entries())
        {
            robotik::SkillSpec say;
            say.name = "Say(" + id + ")";
            say.resources = { resources.require("voice") };
            say.priority = robotik::priority::INTERACTION;
            skills.add<reception::SaySkill>(
                say, voice, m_attention, id, text.scalar());
        }
        robotik::require(
            m_visitors.configure(p_simulation.parameters().at("reception")));
        robotik::SkillSpec check_in;
        check_in.name = "CheckIn";
        check_in.resources = { resources.require("voice") };
        check_in.priority = robotik::priority::INTERACTION;
        auto const& escort = p_simulation.parameters().at("escort");
        bool const mobile = !escort.isNull();
        bool const dialog = p_simulation.mission().findDialog() != nullptr;
        skills.add<reception::CheckInSkill>(check_in,
                                            voice,
                                            ear,
                                            m_attention,
                                            m_visitors,
                                            mobile ? &m_visit : nullptr,
                                            dialog ? &m_said : nullptr);
        if (dialog)
        {
            bindTools(p_simulation.mission().dialog());
        }
        if (mobile)
        {
            m_escort_settings =
                robotik::require(reception::readEscortSettings(escort));
            auto& base = p_simulation.cell()
                             .runtime()
                             .addActuator<reception::PlanarBase>("navigation");
            p_simulation.cell().runtime().connect(
                std::make_unique<reception::PlanarBackend>(base));
            robotik::SkillSpec guide;
            guide.name = "Guide";
            guide.priority = robotik::priority::TASK;
            guide.resources = { resources.require("navigation") };
            auto guide_skill = std::make_unique<reception::EscortSkill>(
                base, m_visit, m_escort_settings, false);
            m_guide = guide_skill.get();
            skills.add(guide, std::move(guide_skill));
            guide.name = "ReturnToDesk";
            skills.add<reception::EscortSkill>(
                guide, base, m_visit, m_escort_settings, true);
        }
        // No camera picture with the perception truth: nothing reads the
        // detectors, so their networks are not loaded.
        if (robotik::fidelityOf(p_simulation.mission().spec().perception, "") ==
            robotik::PerceptionFidelity::Sensed)
        {
            addEyes(p_simulation);
        }

        reception::registerNodes(
            p_simulation.mission().factory(),
            { "greeted", "answered" },
            p_simulation.cell().robot(),
            p_simulation.mission().beliefs(),
            [&p_simulation]() noexcept { return p_simulation.cell().time(); },
            m_attention);
    }

    // -----------------------------------------------------------------------------
    //! The chain that finds people, follows them and knows their faces.
    void addEyes(robotik::Simulation& p_simulation)
    {
        robotik::AssetResolver const& assets =
            p_simulation.cell().desc().assets;
        auto model = [&assets](char const* p_key)
        { return robotik::require(assets.resolveModel(std::string("robotik.reception.") + p_key)); };
        robotik::PerceptionPipeline& eyes = p_simulation.mission().perception();
        // YOLOX: the eyes of the LimX, shared with HumanoidWalk.
        eyes.add<robotik::onnx::YoloxDetector>(
            robotik::require(
                assets.resolveModel("robotik.limx.object_detector")),
            robotik::onnx::YoloxDetector::Settings{});
        eyes.add<robotik::DepthEstimator>(3);
        m_tracker = &eyes.add<robotik::PersonTracker>();
        m_faces = &eyes.add<reception::FaceIdentity>(
            model("face_detector"), model("face_embedder"), reception::FaceIdentity::Settings{});
    }

    // -----------------------------------------------------------------------------
    //! What a visitor may ask in words (scenario check_in_llm). The arguments
    //! come from the signature; the CheckIn skill reads the request filled.
    void bindTools(robotik::MissionDialog& p_dialog)
    {
        using robotik::Param;
        p_dialog.tools().bind(
            "check_in",
            "Register the arrival of a visitor who has a meeting.",
            [this, &p_dialog](std::string p_name,
                              std::string p_host,
                              std::optional<robotik::TimeOfDay> p_time)
            {
                m_said.push_back(
                    { p_dialog.speaker(),
                      { std::move(p_name),
                        std::move(p_host),
                        p_time ? hourOf(*p_time) : std::string{} } });
                return robotik::Launch::skill("CheckIn");
            },
            Param{ .name = "name",
                   .description = "Full name of the visitor",
                   .question = "May I have your name, please?",
                   .examples = { "Alice Dupont" } },
            Param{ .name = "host",
                   .description = "Employee the visitor comes to see, with Ms "
                                  "or Mr",
                   .question = "Whom do you come to see?",
                   .examples = { "Ms Martin" } },
            Param{ .name = "time",
                   .description = "Time of the meeting; the agenda knows it" });
    }

    // -----------------------------------------------------------------------------
    //! "10:00" for 36000 s after midnight, as the agenda writes an hour.
    static std::string hourOf(robotik::TimeOfDay p_time)
    {
        auto const minutes =
            static_cast<int>(std::lround(p_time.since_midnight.value() / 60.0));
        char text[8];
        std::snprintf(text, sizeof(text), "%02d:%02d",
                      (minutes / 60) % 24, minutes % 60);
        return text;
    }

    // -----------------------------------------------------------------------------
    //! A new run: nobody attended to.
    void reset(robotik::Simulation& /*p_simulation*/,
               robotik::Seed /*p_seed*/) override
    {
        m_said.clear();
        m_attention = {};
        m_visitors.reset();
        m_visit = {};
        if (m_faces != nullptr)
        {
            m_faces->reset();
            m_tracker->reset();
        }
    }

    // -----------------------------------------------------------------------------
    //! Arrivals recorded by the robot, independently of the story.
    void measure(robotik::Simulation const& p_simulation,
                 robotik::Metrics& p_metrics) const override
    {
        auto const& detections =
            p_simulation.mission().perception().detections().items;
        auto const people = std::ranges::count_if(
            detections, [](robotik::Detection const& p_detection)
            { return p_detection.label == robotik::PERSON_LABEL; });
        p_metrics.set("reception.person_detections", static_cast<double>(people));
        p_metrics.set("reception.registered",
                      static_cast<double>(m_visitors.countArrivals()));
        auto const& velocity =
            p_simulation.cell().runtime().trueBase().twist.linear;
        p_metrics.set("reception.base_speed",
                      std::hypot(velocity.x.value(), velocity.y.value()));
        p_metrics.set("reception.navigation_mock",
                      m_guide != nullptr ? 1.0 : 0.0);
        p_metrics.set("reception.guide_waiting",
                      m_guide != nullptr && m_guide->isWaiting() ? 1.0 : 0.0);
        p_metrics.set("reception.guide_wait_time",
                      m_guide != nullptr ? m_guide->waitTime().value()
                                         : 0.0);
        // Measure the head pointing error on the floor plane. Compare the head
        // direction with the actual person nearest the attended estimate. The
        // estimated name, such as person_3, can differ from the actor name.
        double gaze = 0.0;
        robotik::WorldPerson const* belief =
            p_simulation.mission().beliefs().findPerson(m_attention.person);
        if (belief != nullptr)
        {
            robotik::Vector3 const believed =
                robotik::beliefFrame(p_simulation.mission()) * belief->position;
            std::string actor;
            double nearest = 1.0;
            for (robotik::EntityDesc const& entity :
                 p_simulation.cell().desc().entities)
            {
                if (entity.type != robotik::EntityDesc::Type::Actor ||
                    p_simulation.requireQuery("shown", { entity.id })
                            .value_or(0.0) <= 0.0)
                {
                    continue;
                }
                robotik::Vector3 const at =
                    p_simulation.cell().requirePose(entity.id).position;
                double const d = std::hypot(at.x - believed.x, at.y - believed.y);
                if (d < nearest)
                {
                    nearest = d;
                    actor = entity.id;
                }
            }
            if (!actor.empty())
            {
                robotik::Robot const& robot = p_simulation.cell().robot();
                robotik::Pose const head =
                    robot.base().pose * robot.requireFramePose("head_pitch_link");
                robotik::Vector3 const forward =
                    head * robotik::Vector3(1.0, 0.0, 0.0) - head.position;
                robotik::Vector3 const to =
                    p_simulation.cell().requirePose(actor).position -
                    head.position;
                gaze = std::abs(std::remainder(
                    std::atan2(to.y, to.x) - std::atan2(forward.y, forward.x),
                    2.0 * std::numbers::pi));
            }
        }
        p_metrics.set("reception.gaze_error", gaze);
    }

private:

    reception::Visit m_visit;
    //! The requests the dialog filled (tool check_in), read by CheckIn.
    std::deque<reception::CheckInSkill::Said> m_said;
    reception::EscortSkill::Settings m_escort_settings;
    reception::EscortSkill* m_guide = nullptr;
    //! The agenda and arrivals of this run, kept inside the plugin.
    reception::VisitorRegister m_visitors;
    //! The person the robot attends to.
    reception::Attention m_attention;
    //! The faces it told apart (a stage of the perception of the mission).
    reception::FaceIdentity* m_faces = nullptr;
    //! The tracks of the people (a stage of the perception of the mission).
    robotik::PersonTracker* m_tracker = nullptr;
};

//! The plugin: its scenarios differ by their files only.
using ReceptionPlugin =
    robotik::LogicPlugin<ReceptionScenario, "robotik.reception">;

ROBOTIK_EXPORT_PLUGIN(ReceptionPlugin)
