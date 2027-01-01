// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file RoboticCell.hpp
//! The robots of one work area, run together: their shared resources, the
//! devices fixed to the area, one clock, and one control cycle for all.
//!
//! This is the part of a cell that exists on a real robot too. It knows no
//! physics engine, no 3D world and no truth: the simulated cell
//! (@ref robotik::SimulatedCell) adds them on top of it. @c make
//! @c check-layers compiles this file without @c Simulation/Backends/ and without the
//! scene.
//!
//! @par Contract
//! - Promises: one step runs every robot in the same order (all commands
//!   out, the shared physics once, all measures in, all sensors); one clock
//!   for all.
//! - Expects: robots and devices are added before @ref
//!   robotik::RoboticCell::activate; then one @ref robotik::RoboticCell::step per
//!   control period.
//! - Errors: a robot id added twice, or a robot added once the cell is
//!   active, throws (a mistake in the code); a name written in C++ that the
//!   cell does not have throws @c std::invalid_argument (methods that start
//!   with @c require).
// ****************************************************************************

#pragma once

#include "RobotIK/Hal/Clock.hpp"
#include "RobotIK/Robot/RobotRuntime.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

class PhysicsWorld;

//! Id of the devices fixed to the cell (world file @c cell:): their
//! resources are @c cell.<device>, so no entity may take this id.
inline constexpr std::string_view CELL_DEVICES = "cell";

// ****************************************************************************
//! Several robots that share resources, devices and one clock, and that
//! move together at each control period.
//!
//! Why: with several robots, the order of a step matters. Every robot sends
//! its commands, then the physics that they share moves once, then every
//! robot reads its measures. One robot that stepped the world alone would
//! move the others too early. This class writes that order once, for the
//! simulator and for hardware.
//!
//! When: a program that drives several robots without a simulated world
//! (hardware, a test with fake drivers) uses it alone. A simulation uses
//! @ref SimulatedCell, which is a cell with a world.
//!
//! How: @ref addRobot loads a robot; its id is its name everywhere
//! (resources @c <robot>.<device>). The devices fixed to the area (a
//! camera above the table) are a robot without joints, @ref devices,
//! not in @ref robots(). The robots share one physics at most (@ref activate
//! refuses two), and the clock follows it.
//!
//! Guarantees: the robots keep the order of @ref addRobot. After
//! @ref activate, a step allocates no memory, with IMUs and range scanners
//! too (checked by @c make @c rt-witness); a camera still allocates its
//! image at the first capture.
//!
//! Limits: no physics is built here: connect a backend to each robot
//! (@c RobotRuntime::connect) before @ref activate. @ref step returns
//! a @c RobotRuntime::StepStatus. Inspect @c RobotRuntime::health for
//! each robot to locate a driver fault. A @ref Mission makes decisions
//! for the cell.
//!
//! @code
//! robotik::RoboticCell cell;
//! robotik::RobotRuntime& arm = cell.addRobot("arm", "arm.urdf");
//! arm.addActuator<robotik::JointGroup>("body");
//! arm.connect(std::make_unique<MyDriver>());
//! robotik::require(cell.activate());
//! cell.step(robotik::Seconds(0.01));   // at each control period
//! @endcode
// ****************************************************************************
class RoboticCell: private compages::NotCopiable
{
public:

    // -------------------------------------------------------------------------
    //! A cell without robot; the devices of the area are there, empty.
    // -------------------------------------------------------------------------
    RoboticCell();
    virtual ~RoboticCell();

    // -------------------------------------------------------------------------
    //! Loads a robot into the cell.
    //! @param p_id Name of the robot: resources are @c <id>.<device>.
    //! @param p_urdf URDF of the robot.
    //! @param p_tool Tool mounted on it, or none.
    //! @return What runs the robot: add its devices and its backend there.
    //! @throws std::invalid_argument if @p p_id is already a robot.
    //! @throws std::logic_error once the cell is active.
    //! @throws std::runtime_error if the URDF cannot be loaded.
    // -------------------------------------------------------------------------
    RobotRuntime& addRobot(std::string const& p_id,
                           std::filesystem::path const& p_urdf,
                           ToolMount const& p_tool = {})
    {
        checkNew(p_id);
        return createRobot(
            p_id, std::make_unique<RobotRuntime>(p_urdf, p_tool, m_resources));
    }

    // -------------------------------------------------------------------------
    //! Same, for a model that the program holds (@ref Urdf): the program of a
    //! robot in service reads no file.
    // -------------------------------------------------------------------------
    RobotRuntime& addRobot(std::string const& p_id,
                           Urdf const& p_urdf,
                           ToolMount const& p_tool = {})
    {
        checkNew(p_id);
        return createRobot(
            p_id, std::make_unique<RobotRuntime>(p_urdf, p_tool, m_resources));
    }

    // -------------------------------------------------------------------------
    //! Fixes robot @p p_child on a link of robot @p p_parent: an arm on a
    //! mobile base. After each step (and @ref reset) the base of the child
    //! follows the link, the true base from the true link and the estimated
    //! base from the estimated one, so its skills and its sensors see the
    //! arm where the base carries it. The child keeps its own joints and
    //! its own backend; a backend that moves its base itself (a free joint)
    //! is overwritten.
    //! @param p_child The robot that is carried.
    //! @param p_parent The robot that carries it; not carried itself.
    //! @param p_link Link of @p p_parent (empty: its base).
    //! @param p_offset Pose of the base of @p p_child in that link.
    //! @throws std::logic_error once the cell is active.
    //! @throws std::invalid_argument if a robot is not in the cell, carries
    //!   itself, is carried twice, or mounts deeper than one level; or if
    //!   the link is unknown.
    // -------------------------------------------------------------------------
    void mount(RobotRuntime& p_child,
               RobotRuntime const& p_parent,
               std::string const& p_link,
               Pose const& p_offset)
    {
        if (m_active)
        {
            raise<std::logic_error>("RoboticCell::mount: the cell is active");
        }
        if (!isMember(p_child) || !isMember(p_parent) || &p_child == &p_parent)
        {
            raise<std::invalid_argument>(
                "RoboticCell::mount: two robots of the cell are needed");
        }
        for (Mount const& mount : m_mounts)
        {
            if (mount.child == &p_child || mount.child == &p_parent ||
                mount.parent == &p_child)
            {
                raise<std::invalid_argument>(
                    "RoboticCell::mount: robot '" + p_child.robot().id() +
                    "' on '" + p_parent.robot().id() +
                    "': a robot is carried once, one level deep");
            }
        }
        m_mounts.push_back(Mount{ &p_child,
                                  &p_parent,
                                  p_parent.robot().requireLink(p_link),
                                  p_offset });
        placeMounted();
    }

    // -------------------------------------------------------------------------
    //! @return The robot that carries @p p_child (see @ref mount), or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime const*
    findCarrier(RobotRuntime const& p_child) const
    {
        for (Mount const& mount : m_mounts)
        {
            if (mount.child == &p_child)
            {
                return mount.parent;
            }
        }
        return nullptr;
    }

    // -------------------------------------------------------------------------
    //! Starts every robot and the devices (@c RobotRuntime::activate): no
    //! robot and no device may be added after it. All or nothing: when one of
    //! them refuses, those already started stop again, so that a cell never
    //! runs with half of its robots. Call it again when the drives are ready.
    //!
    //! The one way to start a cell, on hardware or simulated: a simulated
    //! cell builds its physics here first. Nothing starts by itself at a step.
    //! @return Why a robot did not start, or that two robots have two
    //!   different physics.
    // -------------------------------------------------------------------------
    [[nodiscard]] virtual Result<void> activate();

    // -------------------------------------------------------------------------
    //! Stops every robot and the devices (@c RobotRuntime::deactivate): the
    //! actuators go to their safe state, the drives stop, and @ref step moves
    //! nothing until @ref activate.
    // -------------------------------------------------------------------------
    void deactivate();

    //! @return True from a successful @ref activate to @ref deactivate.
    [[nodiscard]] bool isActive() const
    {
        return m_active;
    }

    // -------------------------------------------------------------------------
    //! Makes one control period pass for every robot: failed actuators to
    //! their safe state and commands out (@ref write), the shared physics
    //! once (@ref advance), measures in and the clock (@ref read), then the
    //! sensors (@ref sense). The same cycle, with the same answers, on real
    //! robots and in a simulation: a simulated cell only adds what its world
    //! does (@ref syncWorld, @ref updateWorld).
    //! @param p_dt Duration of the step.
    //! @return @c OK; @c UNHEALTHY when a backend lost its robot (see
    //!   @c RobotRuntime::health of each robot); @c INVALID_PERIOD when
    //!   @p p_dt is not positive and finite, @c NOT_ACTIVE when a robot or
    //!   the devices are not active (@ref activate), and then nothing
    //!   moved. It does not throw for a problem of a robot nor for a bad
    //!   period.
    // -------------------------------------------------------------------------
    RobotRuntime::StepStatus step(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Starts a new run: every robot and the devices go back to their start
    //! (@c RobotRuntime::reset), the clock to zero. For a simulation.
    //! @throws std::logic_error when a real robot is active: nothing changed.
    // -------------------------------------------------------------------------
    void reset()
    {
        for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
        {
            if (robot->stage() == RobotRuntime::Stage::ACTIVE &&
                !robot->isSimulated())
            {
                raise<std::logic_error>("RoboticCell::reset: robot '" +
                                        robot->robot().id() +
                                        "' is real and active: it would jump to "
                                        "its home. Ask for a move");
            }
        }
        restart();
    }

    // -------------------------------------------------------------------------
    //! Gives the cell another clock than the simulated one, e.g. a
    //! @ref SteadyClock for real robots: one time for all the robots and
    //! all the decisions. By default the cell owns a @ref SimulatedClock that
    //! follows the time of the host robot (the time of its physics).
    //! @param p_clock The clock to read; not owned. It is reset with the
    //!   cell.
    // -------------------------------------------------------------------------
    void useClock(Clock& p_clock)
    {
        m_clock = &p_clock;
    }

    // -------------------------------------------------------------------------
    //! Gives the hour at the start of each run of the simulated clock (the
    //! @c clock: section of a scenario). A clock given by @ref useClock
    //! keeps its own hour (a @ref SteadyClock reads the computer).
    //! @param p_time Time since midnight, e.g. @c parseTimeOfDay("09:40").
    // -------------------------------------------------------------------------
    void setStartOfDay(Seconds p_time)
    {
        m_simulated_clock.setStartOfDay(p_time);
    }

    // --- The robots ----------------------------------------------------------

    // -------------------------------------------------------------------------
    //! The robot of a cell that has one, as its skills see it. A cell with
    //! several robots has no implicit one: name it with @ref requireRobot.
    //! @return The only robot.
    //! @throws std::logic_error when the cell has several robots.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& robot()
    {
        return runtime().robot();
    }

    //! @copydoc robot()
    [[nodiscard]] Robot const& robot() const
    {
        return onlyRuntime().robot();
    }

    // -------------------------------------------------------------------------
    //! @param p_id Robot id, written in C++ (@c "left").
    //! @return The robot, as its skills see it.
    //! @throws std::invalid_argument when the cell has no such robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] Robot& requireRobot(std::string_view p_id)
    {
        return requireRuntime(p_id).robot();
    }

    //! @copydoc requireRobot(std::string_view)
    [[nodiscard]] Robot const& requireRobot(std::string_view p_id) const
    {
        return requireRuntime(p_id).robot();
    }

    //! @return The robot @p p_id (an id read in a file), or null.
    [[nodiscard]] Robot* findRobot(std::string_view p_id);

    //! @copydoc findRobot(std::string_view)
    [[nodiscard]] Robot const* findRobot(std::string_view p_id) const;

    //! @return Every robot as its skills see it, read only, in the order of
    //!   @ref addRobot (the first is @ref robot()).
    [[nodiscard]] std::vector<Robot const*> const& robots() const
    {
        return m_robot_views;
    }

    // -------------------------------------------------------------------------
    //! What runs the robot of a cell that has one: its true base, its
    //! backend, its writable sensors (see @ref RobotRuntime).
    //! @throws std::logic_error when the cell has several robots: name one
    //!   with @ref requireRuntime.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& runtime()
    {
        return const_cast<RobotRuntime&>(std::as_const(*this).onlyRuntime());
    }

    //! @copydoc runtime()
    [[nodiscard]] RobotRuntime const& runtime() const
    {
        return onlyRuntime();
    }

    // -------------------------------------------------------------------------
    //! @param p_id Robot id, written in C++ (@c "left").
    //! @return What runs the robot.
    //! @throws std::invalid_argument when the cell has no such robot.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& requireRuntime(std::string_view p_id)
    {
        return const_cast<RobotRuntime&>(std::as_const(*this).requireRuntime(p_id));
    }

    //! @copydoc requireRuntime(std::string_view)
    [[nodiscard]] RobotRuntime const&
    requireRuntime(std::string_view p_id) const
    {
        RobotRuntime const* const found = findRuntime(p_id);
        if (found == nullptr)
        {
            raise<std::invalid_argument>("The cell has no robot '" +
                                         std::string(p_id) + "'");
        }
        return *found;
    }

    //! @return What runs robot @p p_id (an id read in a file), or null.
    [[nodiscard]] RobotRuntime* findRuntime(std::string_view p_id);

    //! @copydoc findRuntime(std::string_view)
    [[nodiscard]] RobotRuntime const* findRuntime(std::string_view p_id) const;

    //! @return What runs every robot, in the order of @ref addRobot.
    [[nodiscard]] std::vector<std::unique_ptr<RobotRuntime>> const& runtimes()
    {
        return m_robots;
    }

    //! @return What runs every robot, read only, in the order of
    //!   @ref addRobot.
    [[nodiscard]] std::vector<RobotRuntime const*> const& runtimes() const
    {
        return m_runtime_views;
    }

    //! @return The resource manager every robot of the cell shares.
    [[nodiscard]] ResourceManager& resources()
    {
        return *m_resources;
    }

    //! @copydoc resources()
    [[nodiscard]] ResourceManager const& resources() const
    {
        return *m_resources;
    }

    // -------------------------------------------------------------------------
    //! The devices fixed to the area (world file @c cell:), as a robot
    //! without joints and with the id @c cell: a camera above the table, a
    //! speaker of the hall. Their resources are @c cell.<device>. It is not
    //! in @ref robots(): a skill reads it through @c CellContext::devices.
    //!
    //! A plugin adds its own devices here in its setup, as on a robot:
    //! @code
    //! robotik::Camera const& top = p_mission.cell().devices().robot()
    //!     .requireSensor<robotik::Camera>("top_camera");
    //! @endcode
    //! @return What runs the devices of the area; always there, without
    //!   devices when none was added.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime& devices()
    {
        return *m_devices;
    }

    //! @copydoc devices()
    [[nodiscard]] RobotRuntime const& devices() const
    {
        return *m_devices;
    }

    //! @return The physics that the robots share (@ref activate checks that
    //!   there is one), or null on hardware or before the backends are connected.
    [[nodiscard]] PhysicsWorld* physics();

    //! @copydoc physics()
    [[nodiscard]] PhysicsWorld const* physics() const;

    //! @return Time since the reset: the time of the physics in a simulation
    //!   (see @ref useClock).
    [[nodiscard]] Seconds time() const
    {
        return m_clock->now();
    }

    //! @return The hour now, as the time since midnight (see
    //!   @ref setStartOfDay): what a reception robot compares with the
    //!   time of a meeting.
    [[nodiscard]] Seconds timeOfDay() const
    {
        return m_clock->timeOfDay();
    }

    // -------------------------------------------------------------------------
    //! A person says that the robots may move again after a lost link
    //! (@c RobotRuntime::acknowledge of each one). Call it from a button, after
    //! a look at the robots.
    //! @return Why a robot cannot move yet; the others can.
    // -------------------------------------------------------------------------
    [[nodiscard]] Result<void> acknowledge();

    // -------------------------------------------------------------------------
    //! Says what is broken on the robots, for an operator or a log. Not in the
    //! cycle: it builds texts.
    //! @return One sentence per lost robot and per motor in fault
    //!   ("left: joint3: too hot"); empty when all works. The faults of a
    //!   scenario are not here (@ref ResourceManager::hasFault).
    // -------------------------------------------------------------------------
    [[nodiscard]] std::vector<std::string> describeFaults() const;

protected:

    // -------------------------------------------------------------------------
    //! @ref reset once no real robot can jump.
    // -------------------------------------------------------------------------
    void restart();

    // -------------------------------------------------------------------------
    //! First part of @ref step: every robot puts its failed actuators in
    //! their safe state and sends its commands.
    // -------------------------------------------------------------------------
    void write(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Second part of @ref step: the shared physics moves once, if there is
    //! one.
    // -------------------------------------------------------------------------
    void advance(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Third part of @ref step: every robot reads its measures, then the
    //! simulated clock takes the time of the host robot.
    // -------------------------------------------------------------------------
    void read(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! Last part of @ref step: every robot reads its
    //! sensors.
    // -------------------------------------------------------------------------
    void sense();

    // -------------------------------------------------------------------------
    //! @return True when @p p_dt is positive and finite: a step moves the
    //!   clock forward, zero would loop a run forever.
    // -------------------------------------------------------------------------
    [[nodiscard]] static bool isValidPeriod(Seconds p_dt);

    // -------------------------------------------------------------------------
    //! @return @c OK when every backend drives its robot, else
    //!   @c UNHEALTHY.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime::StepStatus healthStatus() const;

    // -------------------------------------------------------------------------
    //! The world of a simulated cell takes the poses of the physics, between
    //! the measures and the sensors of @ref step. A cell of real robots has no
    //! world to move.
    // -------------------------------------------------------------------------
    virtual void syncWorld() {}

    // -------------------------------------------------------------------------
    //! The world of a simulated cell reacts to the step, after the sensors: a
    //! cup takes an object, the contacts are counted.
    // -------------------------------------------------------------------------
    virtual void updateWorld() {}

    // -------------------------------------------------------------------------
    //! @return The robot whose time is the time of the cell: the one that
    //!   carries the shared physics, else the first robot, else the devices.
    // -------------------------------------------------------------------------
    [[nodiscard]] RobotRuntime const& host() const;

private:

    //! A robot fixed on a link of another (see @ref mount).
    struct Mount
    {
        RobotRuntime* child = nullptr;
        RobotRuntime const* parent = nullptr;
        LinkRef link;
        Pose offset;
    };

    //! @return Why the robots do not share one physics.
    [[nodiscard]] Result<void> checkPhysics() const;

    //! @return True when @p p_robot is one of the robots of the cell.
    [[nodiscard]] bool isMember(RobotRuntime const& p_robot) const
    {
        for (std::unique_ptr<RobotRuntime> const& robot : m_robots)
        {
            if (robot.get() == &p_robot)
            {
                return true;
            }
        }
        return false;
    }

    //! Puts each carried robot on its link, from the last measures of its
    //! carrier. Allocates nothing.
    void placeMounted();

    //! The runtime of the only robot; raises std::logic_error when the cell
    //! has several robots.
    [[nodiscard]] RobotRuntime const& onlyRuntime() const
    {
        if (m_robots.size() != 1U)
        {
            std::string ids;
            for (std::unique_ptr<RobotRuntime> const& runtime : m_robots)
            {
                ids += (ids.empty() ? "" : ", ") + runtime->robot().id();
            }
            raise<std::logic_error>("The cell has " +
                                    std::to_string(m_robots.size()) +
                                    " robots (" + ids +
                                    "): name one with requireRobot(id)");
        }
        return *m_robots.front();
    }

    //! Raises when a robot cannot be added: the cell is active, or the id is
    //! taken.
    void checkNew(std::string const& p_id) const
    {
        if (m_active)
        {
            raise<std::logic_error>("RoboticCell::addRobot: robot '" + p_id +
                                    "' added once the cell is active");
        }
        if (findRuntime(p_id) != nullptr)
        {
            raise<std::invalid_argument>("RoboticCell::addRobot: robot '" + p_id +
                                         "' is already in the cell");
        }
    }

    //! Takes a robot whose id is new, while the cell is not active.
    RobotRuntime& createRobot(std::string const& p_id,
                              std::unique_ptr<RobotRuntime> p_runtime);

    //! Moves the simulated clock to the time of the host robot; does nothing
    //! with a clock given by @ref useClock.
    void syncClock();

    //! One for all the robots of the cell.
    std::shared_ptr<ResourceManager> m_resources;
    //! Every robot, in the order of addRobot.
    std::vector<std::unique_ptr<RobotRuntime>> m_robots;
    //! The same runtimes, read only, for @ref runtimes() const.
    std::vector<RobotRuntime const*> m_runtime_views;
    //! The robots as the skills see them, read only, for @ref robots().
    std::vector<Robot const*> m_robot_views;
    //! The devices fixed to the area: a robot without joints.
    std::unique_ptr<RobotRuntime> m_devices;
    //! The default clock: the time of the physics.
    SimulatedClock m_simulated_clock;
    //! The clock of the cell: @ref m_simulated_clock or the one of
    //! @ref useClock.
    Clock* m_clock = &m_simulated_clock;
    //! Robots carried by others, in the order of @ref mount.
    std::vector<Mount> m_mounts;
    //! True while the robots run: no robot may be added.
    bool m_active = false;
};

} // namespace robotik
