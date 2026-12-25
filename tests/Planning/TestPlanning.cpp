// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "main.hpp"

#include "RobotIK/Autonomy/Beliefs.hpp"
#include "RobotIK/Autonomy/Planning/PlanExecutor.hpp"
#include "RobotIK/Autonomy/Planning/PlanningEngine.hpp"
#include "RobotIK/Autonomy/Skills/SkillNodes.hpp"
#include "RobotIK/Autonomy/Skills/SkillScheduler.hpp"
#include "RobotIK/Robot/Resources.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

// A gripper moves blocks between places. Typed, with a constant, a
// derived predicate and a quantified effect.
static char const* const BLOCKS = R"(
; Blocks moved by one gripper.
(define (domain Blocks)
  (:requirements :strips :typing :negative-preconditions :derived-predicates
                 :universal-preconditions :conditional-effects)
  (:types block place - object  cube - block)
  (:constants table - place)
  (:predicates (at ?b - block ?p - place) (holding ?b - block) (hand_empty)
               (busy))
  (:derived (busy) (not (hand_empty)))
  (:action pick
    :parameters (?b - block ?p - place)
    :precondition (and (at ?b ?p) (hand_empty))
    :effect (and (holding ?b) (not (at ?b ?p)) (not (hand_empty))))
  (:action place
    :parameters (?b - block ?p - place)
    :precondition (holding ?b)
    :effect (and (at ?b ?p) (hand_empty) (not (holding ?b))))
  (:action drop_all
    :parameters ()
    :effect (forall (?b - block) (not (holding ?b)))))
)";

// -----------------------------------------------------------------------------
//! Writes a domain to a temporary file and returns its path.
static std::filesystem::path writeDomain(char const* p_name, char const* p_text)
{
    std::filesystem::path const file =
        std::filesystem::temp_directory_path() / p_name;
    std::ofstream(file) << p_text;
    return file;
}

// -----------------------------------------------------------------------------
//! A tiny world: a cube, a bin and a prop the planner ignores.
static std::vector<robotik::PlanningEntity> world()
{
    return { { "Red_Cube", "cube" }, { "bin", "place" }, { "lamp", "" } };
}

// -----------------------------------------------------------------------------
//! Observers for every predicate, bindings for every action.
static robotik::PlanningDomain complete()
{
    robotik::PlanningDomain domain;
    auto unknown = [](robotik::CellContext const&, robotik::Args) noexcept
    { return robotik::Truth::Unknown; };
    domain.observe("at", unknown);
    domain.observe("holding", unknown);
    domain.observe("hand_empty", unknown);
    domain.bind("pick", { "Pick({0})" });
    domain.bind("place", { "Place({1})" }, { { "target", "{1}" } });
    domain.bind("drop_all", {});
    return domain;
}

// -----------------------------------------------------------------------------
//! A planner spec whose goal is at(red_cube, bin).
static robotik::PlannerSpec spec(std::filesystem::path const& p_domain)
{
    robotik::PlannerSpec spec;
    spec.domain = p_domain;
    spec.goal = { robotik::parseLiteral("(at red_cube bin)").take() };
    return spec;
}

// -----------------------------------------------------------------------------
//! A blocks problem whose initial state is the given text.
static std::string problemOf(char const* p_init)
{
    return std::string("(define (problem p) (:domain blocks)\n"
                       "  (:objects red_cube - cube bin - place)\n  (:init ") +
           p_init + ")\n  (:goal (at red_cube bin)))";
}

// -----------------------------------------------------------------------------
TEST(Planning, ReadsLiterals)
{
    robotik::Literal const in = robotik::parseLiteral(" (In Red_Cube  box) ").take();
    EXPECT_TRUE(in.positive);
    EXPECT_EQ(in.atom.predicate, "in");
    ASSERT_EQ(in.atom.args.size(), 2U);
    EXPECT_EQ(in.atom.args[0], "red_cube");
    EXPECT_EQ(robotik::toPddl(in), "(in red_cube box)");
    EXPECT_EQ(robotik::toString(in), "(in red_cube box)");

    robotik::Literal const empty = robotik::parseLiteral("(not hand_empty)").take();
    EXPECT_FALSE(empty.positive);
    EXPECT_TRUE(empty.atom.args.empty());
    EXPECT_EQ(robotik::toPddl(empty), "(not (hand_empty))");
    EXPECT_FALSE(robotik::parseLiteral("(not (busy))").take().positive);
    EXPECT_TRUE(robotik::parseLiteral("hand_empty").take().positive);

    EXPECT_FALSE(robotik::parseLiteral("(in red_cube"));
    EXPECT_FALSE(robotik::parseLiteral("box)"));
    EXPECT_FALSE(robotik::parseLiteral("(in (a) b)"));
    EXPECT_FALSE(robotik::parseLiteral("(not a b)"));
    // A variable belongs to a pattern, never to a goal.
    EXPECT_FALSE(robotik::parseLiteral("(in ?cube box)"));
    robotik::Literal const served = robotik::parsePattern("(in ?Cube box)").take();
    EXPECT_EQ(served.atom.args, (std::vector<std::string>{ "?cube", "box" }));
    EXPECT_FALSE(robotik::parsePattern("(?in a b)"));
    EXPECT_FALSE(robotik::parsePattern("(in ? box)"));
    // The older form says how to write it.
    robotik::Result<robotik::Literal> const old = robotik::parseLiteral("in(a, b)");
    ASSERT_FALSE(old);
    EXPECT_NE(old.error().find("(in red_cube box)"), std::string::npos);
}

// -----------------------------------------------------------------------------
TEST(Planning, ReadsTheDomainSchema)
{
    robotik::DomainSchema const schema = robotik::parseDomain(BLOCKS).take();
    EXPECT_EQ(schema.name, "blocks");
    EXPECT_EQ(schema.types.at("cube"), "block");
    EXPECT_TRUE(robotik::isA(schema, "cube", "block"));
    EXPECT_TRUE(robotik::isA(schema, "cube", "object"));
    EXPECT_FALSE(robotik::isA(schema, "cube", "place"));
    EXPECT_EQ(schema.constants.at("table"), "place");

    ASSERT_TRUE(schema.predicates.contains("at"));
    EXPECT_EQ(schema.predicates.at("at").types,
              (std::vector<std::string>{ "block", "place" }));
    EXPECT_TRUE(schema.predicates.at("hand_empty").types.empty());
    EXPECT_TRUE(schema.predicates.at("busy").derived);

    robotik::ActionSchema const& pick = schema.actions.at("pick");
    ASSERT_EQ(pick.parameters.size(), 2U);
    EXPECT_EQ(pick.parameters[0].name, "b");
    EXPECT_EQ(pick.parameters[1].type, "place");
    ASSERT_EQ(pick.effects.size(), 3U);
    EXPECT_EQ(robotik::toString(pick.effects[0]), "(holding ?b)");
    EXPECT_FALSE(pick.effects[1].positive);
    EXPECT_FALSE(pick.partial);
    EXPECT_TRUE(schema.actions.at("drop_all").partial);

    EXPECT_FALSE(robotik::parseDomain("(define (domain d)"));
    EXPECT_FALSE(robotik::parseDomain("(define (problem p))"));
}

// -----------------------------------------------------------------------------
TEST(Planning, KeepsTheEndEffectsOfDurativeActions)
{
    robotik::DomainSchema const schema = robotik::parseDomain(R"(
        (define (domain t) (:requirements :durative-actions)
          (:predicates (moving) (arrived))
          (:durative-action go :parameters () :duration (= ?duration 2)
            :condition (at start (not (arrived)))
            :effect (and (at start (moving)) (at end (not (moving))) (at end (arrived)))))
    )").take();
    robotik::ActionSchema const& go = schema.actions.at("go");
    EXPECT_TRUE(go.durative);
    ASSERT_EQ(go.effects.size(), 2U);
    EXPECT_EQ(robotik::toString(go.effects[0]), "(not moving)");
    EXPECT_EQ(robotik::toString(go.effects[1]), "arrived");
}

// -----------------------------------------------------------------------------
TEST(Planning, ExpandsBindings)
{
    std::vector<std::string> const args{ "red_cube", "box" };
    EXPECT_EQ(robotik::expand("Transit({1})", args), "Transit(box)");
    EXPECT_EQ(robotik::expand("Move({0},{1})", args), "Move(red_cube,box)");
    EXPECT_EQ(robotik::expand("Home", args), "Home");
    EXPECT_EQ(robotik::expand("{x}", args), "{x}");
    EXPECT_THROW((void)robotik::expand("{2}", args), std::out_of_range);
}

// -----------------------------------------------------------------------------
TEST(Planning, KairosSolvesAndReportsErrors)
{
    std::unique_ptr<robotik::PlanningEngine> engine =
        robotik::makeKairosPlanner();
    ASSERT_EQ(engine->load(BLOCKS, "blocks.pddl"), "");

    robotik::PlanningResult const solved =
        engine->solve(problemOf("(at red_cube table) (hand_empty)"), {});
    ASSERT_TRUE(robotik::solved(solved)) << solved.diagnostics;
    ASSERT_EQ(solved.steps.size(), 2U);
    EXPECT_EQ(robotik::toPddl(solved.steps[0]), "(pick red_cube table)");
    EXPECT_EQ(robotik::toPddl(solved.steps[1]), "(place red_cube bin)");
    EXPECT_NE(solved.report.find("(pick red_cube table)"), std::string::npos);

    // Same input, same plan.
    EXPECT_EQ(
        engine->solve(problemOf("(at red_cube table) (hand_empty)"), {}).steps,
        solved.steps);

    // Nothing holds the cube and it is nowhere: no plan.
    robotik::PlanningResult const stuck =
        engine->solve(problemOf("(hand_empty)"), {});
    EXPECT_FALSE(robotik::solved(stuck));
    EXPECT_NE(stuck.status, robotik::PlanningResult::Status::Invalid);

    robotik::PlanningResult const bad =
        engine->solve(problemOf("(at red_cube nowhere)"), {});
    EXPECT_EQ(bad.status, robotik::PlanningResult::Status::Invalid);
    EXPECT_NE(bad.diagnostics.find("nowhere"), std::string::npos)
        << bad.diagnostics;

    EXPECT_NE(engine->load("(define (domain d) (:predicates (p))) (:action",
                           "bad.pddl"),
              "");
}

// -----------------------------------------------------------------------------
TEST(Planning, ExecutorAcceptsAConsistentSetup)
{
    robotik::ResourceManager resources;
    robotik::SkillScheduler skills(resources);
    bt::NodeFactory factory;
    robotik::PlanningDomain const domain = complete();
    robotik::PlanExecutor const executor(
        spec(writeDomain("robotik_blocks.pddl", BLOCKS)),
        world(),
        domain,
        "My scenario",
        factory,
        skills);
    ASSERT_EQ(executor.objects().size(), 2U);
    EXPECT_EQ(executor.objects()[0].id, "Red_Cube");
    EXPECT_EQ(executor.objects()[0].name, "red_cube");
    EXPECT_EQ(executor.objects()[0].type, "cube");
    EXPECT_EQ(executor.nodes({ "place", { "Red_Cube", "bin" } }),
              (std::vector<std::string>{ "Place(bin)" }));
    EXPECT_EQ(executor.state(), robotik::PlanState::Planning);

    // A goal made by a tool names the entity by its id.
    robotik::PlannerSpec by_id = spec(writeDomain("robotik_blocks.pddl", BLOCKS));
    by_id.goal = { robotik::Literal{ { "at", { "Red_Cube", "bin" } } } };
    EXPECT_NO_THROW(robotik::PlanExecutor(
        by_id, world(), domain, "My scenario", factory, skills));
}

// -----------------------------------------------------------------------------
TEST(Planning, ExecutorListsEveryProblemOfTheSetup)
{
    robotik::ResourceManager resources;
    robotik::SkillScheduler skills(resources);
    bt::NodeFactory factory;
    robotik::PlanningDomain domain = complete();
    domain.observe("hold",
                   [](robotik::CellContext const&, robotik::Args) noexcept
                   { return robotik::Truth::True; });
    domain.bind("place", { "Place({2})" });
    robotik::PlanningDomain partial = domain;
    partial.clear();
    partial.bind("pick", { "Pick({0})" });

    std::vector<robotik::PlanningEntity> bad_world = world();
    bad_world[1].kind = "shelf";

    robotik::PlannerSpec bad_spec =
        spec(writeDomain("robotik_blocks.pddl", BLOCKS));
    bad_spec.facts = { robotik::parseLiteral("(at bin red_cube)").take() };
    bad_spec.goal = { robotik::parseLiteral("(in red_cube bin)").take(),
                      robotik::parseLiteral("(at red_cube)").take() };

    auto message = [&](robotik::PlannerSpec const& p_spec,
                       std::vector<robotik::PlanningEntity> const& p_world,
                       robotik::PlanningDomain const& p_domain)
    {
        try
        {
            robotik::PlanExecutor const executor(
                p_spec, p_world, p_domain, "s", factory, skills);
        }
        catch (std::runtime_error const& error)
        {
            return std::string(error.what());
        }
        return std::string();
    };
    std::string const text = message(bad_spec, bad_world, domain);
    EXPECT_NE(text.find("kind 'shelf'"), std::string::npos) << text;
    EXPECT_NE(text.find("observer 'hold'"), std::string::npos) << text;
    EXPECT_NE(text.find("uses {2}"), std::string::npos) << text;
    EXPECT_NE(text.find("(in red_cube bin): unknown predicate"),
              std::string::npos)
        << text;
    EXPECT_NE(text.find("expects 2 argument(s)"), std::string::npos) << text;
    EXPECT_NE(text.find("'bin' is a shelf, not a block"), std::string::npos)
        << text;

    std::string const missing = message(
        spec(writeDomain("robotik_blocks.pddl", BLOCKS)), world(), partial);
    EXPECT_NE(missing.find("predicate 'holding' has no observer"),
              std::string::npos)
        << missing;
    EXPECT_NE(missing.find("action 'place' has no binding"), std::string::npos)
        << missing;
    EXPECT_EQ(missing.find("predicate 'busy'"), std::string::npos)
        << "derived: no observer needed";

    std::string const invalid =
        message(spec(writeDomain("robotik_bad.pddl", "(define (domain d)")),
                world(),
                domain);
    EXPECT_NE(invalid.find("robotik_bad.pddl"), std::string::npos) << invalid;
}

// -----------------------------------------------------------------------------
//! Ticks @p p_executor until it ends or 200 ticks of 0.1 s go by.
static robotik::PlanState runToEnd(robotik::PlanExecutor& p_executor)
{
    robotik::Beliefs beliefs;
    double time = 0.0;
    for (int i = 0; i < 200; ++i)
    {
        robotik::CellContext const context{ .beliefs = beliefs,
                                            .time = robotik::Seconds(time),
                                            .dt = robotik::Seconds(0.1) };
        p_executor.tick(context);
        if (p_executor.state() == robotik::PlanState::Succeeded ||
            p_executor.state() == robotik::PlanState::Failed)
        {
            break;
        }
        time += 0.1;
    }
    return p_executor.state();
}

// -----------------------------------------------------------------------------
TEST(Planning, AnObservedGoalTheBeliefsCannotTellIsNotReached)
{
    // The goal is a fact of the scenario, and no observer can tell it: the
    // plan is empty and done at once.
    robotik::ResourceManager resources;
    robotik::SkillScheduler skills(resources);
    bt::NodeFactory factory;
    robotik::PlanningDomain const domain = complete();
    robotik::PlannerSpec given =
        spec(writeDomain("robotik_blocks.pddl", BLOCKS));
    given.facts = { robotik::parseLiteral("(at red_cube bin)").take() };

    // Without verify: observed, a goal nobody can tell counts as reached.
    robotik::PlanExecutor trusting(
        given, world(), domain, "s", factory, skills);
    EXPECT_EQ(runToEnd(trusting), robotik::PlanState::Succeeded);

    // With it, the beliefs must confirm the goal: the plan fails, and says
    // why.
    given.observed = true;
    robotik::PlanExecutor strict(given, world(), domain, "s", factory, skills);
    EXPECT_EQ(runToEnd(strict), robotik::PlanState::Failed);
    bool told = false;
    for (robotik::PlanningRecord const& record : strict.history())
    {
        told = told || record.cause.find("not confirmed by the beliefs") !=
                           std::string::npos;
    }
    EXPECT_TRUE(told) << strict.failure();
}

// -----------------------------------------------------------------------------
//! A small walk: the robot is at a place, and goes to another one.
static char const* const WALK = R"(
(define (domain walk) (:requirements :strips :typing :negative-preconditions)
  (:types place)
  (:predicates (at ?p - place) (lit))
  (:action go :parameters (?from ?to - place)
    :precondition (and (at ?from) (not (at ?to)))
    :effect (and (at ?to) (not (at ?from)))))
)";

// ****************************************************************************
//! A skill that runs until a test lets it end.
// ****************************************************************************
class Held final: public robotik::Skill
{
public:

    // -----------------------------------------------------------------------------
    robotik::Status tick(robotik::RobotContext&, robotik::Seconds) override
    {
        return result;
    }

    robotik::Status result = robotik::Status::RUNNING;
};

// ****************************************************************************
//! An executor of @c WALK, stepped by a test.
// ****************************************************************************
class Walk
{
public:

    // -----------------------------------------------------------------------------
    explicit Walk(robotik::PlannerSpec p_spec = {},
                  std::shared_ptr<robotik::PlanningEngine> p_engine =
                      robotik::makeKairosPlanner())
        : robot(repoFile("tests/data/robots/simple_revolute_robot.urdf")),
          skills(robot.getResources()),
          context{ { beliefs }, robot.robot() }
    {
        auto go = std::make_unique<Held>();
        auto look = std::make_unique<Held>();
        walking = go.get();
        looking = look.get();
        skills.add({ .name = "Go(b)" }, std::move(go));
        look_id = skills.add({ .name = "Look" }, std::move(look));
        robotik::registerSkills(factory, skills);
        domain.observe("at", [this](robotik::CellContext const&, robotik::Args p_args)
                       { return robotik::truth(p_args[0] == place); });
        domain.observe("lit", [this](robotik::CellContext const&, robotik::Args)
                       { return robotik::truth(lit); });
        domain.bind("go", { "Go({1})" });
        p_spec.domain = writeDomain("robotik_walk.pddl", WALK);
        p_spec.goal = { robotik::parseLiteral("(at b)").take() };
        executor = std::make_unique<robotik::PlanExecutor>(
            p_spec,
            std::vector<robotik::PlanningEntity>{
                { "a", "place" }, { "b", "place" }, { "c", "place" } },
            domain,
            "walk",
            factory,
            skills,
            std::move(p_engine));
        executor->reset(robotik::Seed(1U));
    }

    // -----------------------------------------------------------------------------
    //! One decision of 0.1 s.
    void tick()
    {
        context.dt = robotik::Seconds(0.1);
        executor->tick(context);
        skills.update(context);
        context.time = context.time + context.dt;
    }

    robotik::RobotRuntime robot;
    robotik::SkillScheduler skills;
    bt::NodeFactory factory;
    robotik::Beliefs beliefs;
    robotik::RobotContext context;
    robotik::PlanningDomain domain;
    std::string place = "a";
    bool lit = false;
    Held* walking = nullptr;
    Held* looking = nullptr;
    robotik::SkillId look_id{};
    std::unique_ptr<robotik::PlanExecutor> executor;
};

// -----------------------------------------------------------------------------
TEST(Planning, APlanCostsItsLatencyWhateverTheComputer)
{
    Walk walk({ .latency = robotik::Seconds(0.5) });
    walk.tick(); // asks, at 0 s
    int waited = 0;
    while (walk.executor->isThinking() && waited < 100)
    {
        EXPECT_EQ(walk.executor->state(), robotik::PlanState::Planning);
        walk.tick();
        ++waited;
    }
    EXPECT_EQ(waited, 5) << "0.5 s of the mission, not of the wall";
    EXPECT_EQ(walk.executor->state(), robotik::PlanState::Executing);
    ASSERT_EQ(walk.executor->plan().size(), 1U);
    EXPECT_EQ(robotik::toPddl(walk.executor->plan()[0]), "(go a b)");
}

// -----------------------------------------------------------------------------
TEST(Planning, AChangeThatDoesNotTouchThePlanIsIgnored)
{
    Walk walk({ .latency = robotik::Seconds(0.3) });
    walk.tick();
    walk.lit = true; // while the planner thinks; no action reads it
    for (int i = 0; i < 4; ++i)
    {
        walk.tick();
    }
    EXPECT_EQ(walk.executor->state(), robotik::PlanState::Executing);
    EXPECT_EQ(walk.executor->history().size(), 1U);
}

// -----------------------------------------------------------------------------
TEST(Planning, APlanForAWorldThatIsGoneIsNeverStarted)
{
    // Somebody moves the robot while the planner thinks, again and again.
    Walk walk({ .max_replans = 1U, .latency = robotik::Seconds(0.1) });
    for (int i = 0; i < 100; ++i)
    {
        walk.place = walk.place == "a" ? "c" : "a";
        walk.tick();
        EXPECT_NE(walk.executor->state(), robotik::PlanState::Executing);
    }
    EXPECT_EQ(walk.executor->state(), robotik::PlanState::Failed);
    EXPECT_EQ(walk.executor->getFailureCause(), robotik::PlanFailure::Unstable);

    // Moved once, then the world is calm: a plan from the place of now.
    Walk calm({ .latency = robotik::Seconds(0.1) });
    calm.tick();
    calm.place = "c";
    for (int i = 0; i < 6; ++i)
    {
        calm.tick();
    }
    ASSERT_EQ(calm.executor->plan().size(), 1U);
    EXPECT_EQ(robotik::toPddl(calm.executor->plan()[0]), "(go c b)");
}

// -----------------------------------------------------------------------------
TEST(Planning, ABackgroundPlanComesWhenItIsFound)
{
    Walk walk({ .background = true });
    walk.tick();
    // On a robot each step lasts; here the test waits for the thread.
    for (int i = 0; i < 2000 && walk.executor->isThinking(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        walk.tick();
    }
    EXPECT_EQ(walk.executor->state(), robotik::PlanState::Executing);
    // Dropped while it thinks: the thread ends, nothing is left.
    walk.executor->replan("test");
    walk.tick();
    EXPECT_TRUE(walk.executor->isThinking());
    walk.executor->cancel();
    EXPECT_FALSE(walk.executor->isThinking());
}

// -----------------------------------------------------------------------------
TEST(Planning, APlanCancelsItsOwnSkillsOnly)
{
    for (bool const fails : { true, false })
    {
        Walk walk;
        robotik::RunId const look = walk.skills.request(walk.look_id);
        for (int i = 0; i < 5; ++i)
        {
            walk.tick();
        }
        robotik::SkillId const go = walk.skills.find("Go(b)");
        ASSERT_EQ(walk.skills.state(go), robotik::SkillState::Running);
        ASSERT_EQ(walk.skills.state(look), robotik::SkillState::Running);
        if (fails)
        {
            walk.walking->result = robotik::Status::FAILURE;
        }
        else
        {
            walk.executor->replan("somebody asks for another goal");
        }
        walk.tick();
        walk.tick();
        EXPECT_EQ(walk.skills.state(look), robotik::SkillState::Running)
            << "asked by somebody else";
    }
}

// ****************************************************************************
//! A planner that always gives the same answer.
// ****************************************************************************
class Oracle final: public robotik::PlanningEngine
{
public:

    // -----------------------------------------------------------------------------
    explicit Oracle(robotik::PlanningResult::Status p_status)
        : m_status(p_status)
    {
    }

    // -----------------------------------------------------------------------------
    std::string load(std::string const&, std::filesystem::path const&) override
    {
        return {};
    }

    // -----------------------------------------------------------------------------
    robotik::PlanningResult solve(std::string const&,
                                  robotik::PlanningOptions const&) override
    {
        robotik::PlanningResult result;
        result.status = m_status;
        return result;
    }

private:

    robotik::PlanningResult::Status m_status;
};

// -----------------------------------------------------------------------------
TEST(Planning, TellsWhyAGoalIsNotReached)
{
    using Status = robotik::PlanningResult::Status;
    using robotik::PlanFailure;
    for (auto const& [status, cause] :
         std::vector<std::pair<Status, PlanFailure>>{
             { Status::Unsolvable, PlanFailure::NoPlan },
             { Status::NoPlanFound, PlanFailure::NoPlan },
             { Status::TimedOut, PlanFailure::GaveUp },
             { Status::GaveUp, PlanFailure::GaveUp },
             { Status::Invalid, PlanFailure::BadSetup } })
    {
        Walk walk({ .max_replans = 0U }, std::make_shared<Oracle>(status));
        EXPECT_EQ(walk.executor->getFailureCause(), PlanFailure::None);
        walk.tick();
        EXPECT_EQ(walk.executor->state(), robotik::PlanState::Failed);
        EXPECT_EQ(walk.executor->getFailureCause(), cause)
            << robotik::toString(status);
    }
    Walk lazy({ .max_replans = 0U });
    lazy.walking->result = robotik::Status::FAILURE;
    for (int i = 0; i < 6; ++i)
    {
        lazy.tick();
    }
    EXPECT_EQ(lazy.executor->state(), robotik::PlanState::Failed);
    EXPECT_EQ(lazy.executor->getFailureCause(), PlanFailure::Step)
        << "the plan was there, the skill failed";
}

// -----------------------------------------------------------------------------
TEST(Planning, KairosTellsWhetherAPlanStillWorks)
{
    std::unique_ptr<robotik::PlanningEngine> const engine =
        robotik::makeKairosPlanner();
    ASSERT_EQ(engine->load(BLOCKS, "blocks.pddl"), "");
    robotik::PlanningResult const plan =
        engine->solve(problemOf("(at red_cube table) (hand_empty)"), {});
    ASSERT_EQ(plan.steps.size(), 2U);
    EXPECT_TRUE(engine->isValid(problemOf("(at red_cube table) (hand_empty)"),
                                plan.steps));
    EXPECT_FALSE(engine->isValid(problemOf("(hand_empty)"), plan.steps))
        << "the cube is gone";
}

// -----------------------------------------------------------------------------
TEST(Planning, KairosDropsTheSearchesNobodyWantsAnyMore)
{
    // Requests that replace each other without waiting: only the last one
    // has an answer, and it is the right one.
    std::unique_ptr<robotik::PlanningEngine> const engine =
        robotik::makeKairosPlanner();
    ASSERT_EQ(engine->load(BLOCKS, "blocks.pddl"), "");
    for (int i = 0; i < 50; ++i)
    {
        engine->submit(problemOf("(hand_empty)"), {});
        if (i % 3 == 0)
        {
            engine->cancel();
            EXPECT_FALSE(engine->isReady());
        }
        engine->submit(problemOf("(at red_cube table) (hand_empty)"), {});
        robotik::PlanningResult const last = engine->take();
        ASSERT_TRUE(robotik::solved(last)) << i;
        EXPECT_EQ(last.steps.size(), 2U);
        EXPECT_FALSE(engine->isReady()) << "an answer is given once";
    }
}
