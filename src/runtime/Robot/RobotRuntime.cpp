// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/RobotRuntime.hpp"

#include "RobotIK/Robot/Kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace robotik
{

//! Why a robot whose link works does not move (@ref RobotBackend::Health::why).
static constexpr char const* WRONG_MACHINE =
    "the machine is not the one expected";
static constexpr char const* NOT_CALIBRATED = "the machine has no calibration";
static constexpr char const* TO_ACKNOWLEDGE =
    "the link is back: look at the robot, then acknowledge";

// -----------------------------------------------------------------------------
RobotRuntime::~RobotRuntime()
{
    if (!m_simulated)
    {
        deactivate(); // The motors of a real robot do not stay alone.
    }
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::prepare()
{
    if (m_stage != Stage::CONFIGURED)
    {
        return {};
    }
    m_motion_monitor.reserve(m_robot.m_joints.countJoints());
    // The sensors find their links now: a sample searches no name.
    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        ROBOTIK_TRY(m_robot.m_sensors[i].prepare(*this));
    }
    m_stage = Stage::PREPARED;
    return {};
}

// -----------------------------------------------------------------------------
void RobotRuntime::deactivate()
{
    if (m_stage != Stage::ACTIVE)
    {
        return;
    }
    SafetyScope const safety(*m_robot.m_resources);
    for (std::size_t i = 0; i < m_robot.m_actuators.countDevices(); ++i)
    {
        m_robot.m_actuators[i].disable(m_robot);
    }
    // The backend gets the safe state, then stops its drives.
    if (m_backend)
    {
        m_backend->deactivate(*m_io);
    }
    m_stage = Stage::PREPARED;
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::activate()
{
    ROBOTIK_TRY(prepare());
    if (m_stage == Stage::ACTIVE)
    {
        return {};
    }
    auto const refuse = [this](std::string const& p_why)
    { return failure("robot '" + m_robot.id() + "' did not start: " + p_why); };
    // Without power first: a wrong robot is refused before it can move, and the
    // drives start with the position that they must hold.
    Result<void> held = checkIdentity();
    if (held)
    {
        held = synchronize();
    }
    if (!held)
    {
        return refuse(held.error());
    }
    if (m_backend && !m_backend->activate(*m_io))
    {
        // Not started: the steps move nothing, the health says why.
        m_health = m_backend->health();
        if (m_health.ok || m_health.why == nullptr || *m_health.why == '\0')
        {
            m_health = { false, "its driver refused and gave no reason" };
        }
        return refuse(m_health.why);
    }
    // Again with power: an arm moves a little when its brakes open.
    held = synchronize();
    if (!held)
    {
        m_backend->deactivate(*m_io);
        return refuse(held.error());
    }
    if (!m_simulated)
    {
        m_health = {};
        if (m_link != Link::UP)
        {
            setLink(Link::UP); // To start the robot again is to acknowledge.
        }
    }
    m_stage = Stage::ACTIVE;
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::setCalibration(Calibration p_calibration)
{
    std::string const who = "calibration of robot '" + m_robot.id() + "': ";
    if (m_stage == Stage::ACTIVE)
    {
        return failure(who + "deactivate the robot first");
    }
    if (p_calibration.model != m_robot.model().name)
    {
        return failure(who + "it is for the model '" + p_calibration.model +
                       "', not '" + m_robot.model().name + "'");
    }
    JointSet& joints = m_robot.m_joints;
    constexpr double UNKNOWN = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> offsets(joints.countJoints(), UNKNOWN);
    auto const read = [&](auto const& p_table, bool p_slides) -> Result<void>
    {
        for (auto const& [name, offset] : p_table)
        {
            JointId const id = joints.find(name);
            if (id == NO_JOINT || joints.isPrismatic(id) != p_slides ||
                !std::isfinite(offset.value()))
            {
                return failure(who + "no joint '" + name + "' that " +
                               (p_slides ? "slides" : "turns") +
                               ", or its offset is not a number");
            }
            offsets[id] = offset.value();
        }
        return success();
    };
    ROBOTIK_TRY(read(p_calibration.offsets.angles, false));
    ROBOTIK_TRY(read(p_calibration.offsets.lengths, true));
    // A file cut in the middle is a valid text with fewer lines: a joint that is
    // not there has an unknown error, not a null one.
    for (JointId id = 0; id < offsets.size(); ++id)
    {
        if (std::isnan(offsets[id]))
        {
            return failure(who + "joint '" + joints.name(id) +
                           "' has no offset. Write 0 if its encoder is right");
        }
    }
    // The backend keeps a view on this array: it stays at its place.
    std::ranges::copy(offsets, joints.m_offsets.begin());
    m_calibration = std::move(p_calibration);
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    return {};
}

// -----------------------------------------------------------------------------
//! Compares the motors that answer with those of the profile.
static Result<void> checkMotorsOf(HardwareProfile const& p_profile,
                                  RobotBackend::Identity const& p_machine)
{
    if (p_machine.motors.empty())
    {
        return p_profile.needs_motors
                   ? failure("its hardware profile asks which motors answer, "
                             "and the driver does not say it")
                   : success();
    }
    for (HardwareProfile::Motor const& wanted : p_profile.motors)
    {
        std::string const which = "the motor " + std::to_string(wanted.id) +
                                  " (" + wanted.joint + ") ";
        auto const found = std::ranges::find(
            p_machine.motors, wanted.id, &RobotBackend::Identity::Motor::id);
        if (found == p_machine.motors.end())
        {
            return failure(which + "does not answer");
        }
        // A wrong ratio moves the joint to a wrong angle, without an error.
        if (found->ratio != 0.0 &&
            !(std::abs(found->ratio - wanted.ratio) <= 1e-3 * wanted.ratio))
        {
            return failure(
                which + "has a gearbox of " + std::to_string(found->ratio) +
                ", the program is for " + std::to_string(wanted.ratio));
        }
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::checkIdentity()
{
    if (!m_backend)
    {
        return {};
    }
    if (m_simulated)
    {
        if (m_calibration)
        {
            return failure("a simulator has no encoder to calibrate");
        }
        return {};
    }
    RobotBackend::Identity machine = m_backend->identity();
    std::string const& model = m_robot.model().name;
    if (!machine.model.empty() && machine.model != model)
    {
        m_health = { false, WRONG_MACHINE };
        return failure("the machine is a '" + machine.model +
                       "', the program is for '" + model + "'");
    }
    if (m_calibration && !m_calibration->serial.empty() &&
        machine.serial != m_calibration->serial)
    {
        m_health = { false, WRONG_MACHINE };
        return failure("the calibration is for the machine '" +
                       m_calibration->serial + "', " +
                       (machine.serial.empty()
                            ? "and this one does not give its number"
                            : "this one is '" + machine.serial + "'"));
    }
    if (m_hardware.needs_calibration && !m_calibration)
    {
        m_health = { false, NOT_CALIBRATED };
        return failure("its hardware profile asks for the calibration of this "
                       "machine (setCalibration)");
    }
    if (m_hardware.needs_serial && machine.serial.empty())
    {
        m_health = { false, WRONG_MACHINE };
        return failure("its hardware profile asks for a serial number, and the "
                       "machine does not give one");
    }
    if (m_hardware.needs_serial && m_hardware.needs_calibration &&
        m_calibration->serial.empty())
    {
        m_health = { false, NOT_CALIBRATED };
        return failure(
            "its calibration has no serial number: nothing says that "
            "it is the one of the machine '" +
            machine.serial + "'");
    }
    if (Result<void> const motors = checkMotorsOf(m_hardware, machine); !motors)
    {
        m_health = { false, WRONG_MACHINE };
        return motors;
    }
    if (!m_hardware.revision.empty() && machine.revision != m_hardware.revision)
    {
        m_health = { false, WRONG_MACHINE };
        return failure("the program is for the revision '" +
                       m_hardware.revision + "', " +
                       (machine.revision.empty()
                            ? "and the machine does not give its own"
                            : "the machine is '" + machine.revision + "'"));
    }
    if (m_stage == Stage::ACTIVE && (machine.model != m_machine.model ||
                                     machine.serial != m_machine.serial))
    {
        m_health = { false, WRONG_MACHINE };
        return failure("it was the machine '" + m_machine.serial +
                       "', and now '" + machine.serial +
                       "' answers. Deactivate the robot, then start it again");
    }
    m_machine = std::move(machine);
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::synchronize()
{
    // A simulator puts the robot where the program says: nothing to learn.
    if (m_simulated)
    {
        return {};
    }
    m_robot.m_joints.forgetMeasures();
    m_backend->read(*m_io);
    takeMeasuredBase();
    // First of all: a drive that is cut may still give its last position.
    m_health = m_backend->health();
    if (!m_health.ok)
    {
        return failure(m_health.why);
    }
    ROBOTIK_TRY(holdWhereItIs());
    m_robot.updateKinematics();
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::holdWhereItIs()
{
    JointSet& joints = m_robot.m_joints;
    JointSet::Measured const found = joints.holdMeasured();
    if (found.placement == JointSet::Placement::GOOD)
    {
        return {};
    }
    m_health = { false, JointSet::describe(found.placement) };
    std::string const who = "joint '" + joints.name(found.joint) + "' ";
    if (found.placement == JointSet::Placement::UNKNOWN)
    {
        return failure(who + "has no valid position");
    }
    return failure(who +
                   "is outside its limits. Move it inside by hand, or check "
                   "that the calibration is the one of this machine");
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::acknowledge()
{
    if (m_link == Link::UP)
    {
        return {};
    }
    auto const refuse = [this](std::string const& p_why)
    {
        return failure("robot '" + m_robot.id() +
                       "' cannot move yet: " + p_why);
    };
    if (m_link == Link::LOST || m_link == Link::BLIND)
    {
        return refuse(m_health.why);
    }
    // The same checks as at a start: during the loss, a person may have moved
    // the arm, or plugged another one. From here no target goes out, whatever
    // the link does, before a check that is complete.
    m_unchecked = true;
    Result<void> checked = checkIdentity();
    if (!m_backend->health().ok)
    {
        // Lost again, or the drive did not answer: the agreement was for the
        // loss before.
        m_health = m_backend->health();
        loseLink();
        return refuse(m_health.why);
    }
    if (!checked)
    {
        m_link = Link::REFUSED;
        return refuse(checked.error());
    }
    // A new measure: the one of the last step may be old already.
    checked = synchronize();
    if (!checked)
    {
        if (m_backend->health().ok)
        {
            m_link = Link::BLIND;
        }
        else
        {
            loseLink();
        }
        return refuse(checked.error());
    }
    setLink(Link::UP);
    return {};
}

// -----------------------------------------------------------------------------
void RobotRuntime::release()
{
    // The faults said by the backend end with it; those of a scenario stay.
    ActuatorSet const& actuators = m_robot.m_actuators;
    for (std::size_t i = 0; i < actuators.countDevices(); ++i)
    {
        ResourceId const id = actuators.resource(i);
        m_robot.m_resources->restore(id, FaultCause::LINK);
        m_robot.m_resources->restore(id, FaultCause::MOTOR);
    }
    m_link = Link::UP;
    m_unchecked = false;
    m_motor_fault = false;
    m_stage = Stage::CONFIGURED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::plug(std::unique_ptr<RobotBackend> p_backend)
{
    m_backend = std::move(p_backend);
    m_physics = dynamic_cast<PhysicsWorld*>(m_backend.get());
    m_simulated =
        !m_backend || m_physics != nullptr || m_backend->isSimulated();
    m_io.reset();
    if (m_backend)
    {
        // The joints are loaded: their arrays keep their place from now on.
        m_io.emplace(m_robot.m_joints.openIo(m_true_base));
        m_held = m_robot.m_joints.m_positions;
        m_backend->attach(*m_io);
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::takeMeasuredBase()
{
    if (m_io && m_io->takeBaseMeasured())
    {
        measureBase(m_true_base);
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::holdPosture(JointPosture const& p_posture)
{
    JointSet& joints = m_robot.m_joints;
    for (auto const& [name, angle] : p_posture.angles)
    {
        JointId const id = joints.find(name);
        joints.setHome(id, angle.value());
        joints.place(id, angle.value());
    }
    for (auto const& [name, length] : p_posture.lengths)
    {
        JointId const id = joints.find(name);
        joints.setHome(id, length.value());
        joints.place(id, length.value());
    }
    m_robot.m_joints.hold();
    if (m_backend && (m_simulated || m_stage != Stage::ACTIVE))
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::placeBase(Pose const& p_pose)
{
    m_start = p_pose;
    m_robot.m_base = BaseState{ p_pose, {} };
    m_true_base = m_robot.m_base;
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::restart()
{
    m_time = Seconds{};
    m_motion_monitor.reset();
    m_robot.m_base = BaseState{ m_start, {} };
    m_true_base = m_robot.m_base;
    for (JointId id = 0; id < m_robot.m_joints.countJoints(); ++id)
    {
        m_robot.m_joints.place(id, m_robot.m_joints.home(id));
    }
    if (m_backend)
    {
        m_backend->reset(*m_io);
        takeMeasuredBase();
    }
    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        m_robot.m_sensors[i].rewind();
    }
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotRuntime::step(Seconds p_dt)
{
    StepStatus const status = move(p_dt);
    if (status == StepStatus::OK || status == StepStatus::UNHEALTHY)
    {
        sense();
    }
    return status;
}

// -----------------------------------------------------------------------------
RobotRuntime::StepStatus RobotRuntime::move(Seconds p_dt)
{
    // A step moves the clock forward; zero would loop a run forever.
    if (!(p_dt.value() > 0.0) || !std::isfinite(p_dt.value()))
    {
        return StepStatus::INVALID_PERIOD;
    }
    if (m_in_cell)
    {
        return StepStatus::IN_CELL;
    }
    if (m_stage != Stage::ACTIVE)
    {
        return StepStatus::NOT_ACTIVE;
    }
    secure();
    write(p_dt);
    if (m_physics != nullptr)
    {
        m_physics->advance(p_dt);
    }
    read(p_dt);
    return m_health.ok ? StepStatus::OK : StepStatus::UNHEALTHY;
}

// -----------------------------------------------------------------------------
void RobotRuntime::secure()
{
    // A safe state is written whoever holds the actuator.
    SafetyScope const safety(*m_robot.m_resources);
    for (std::size_t i = 0; i < m_robot.m_actuators.countDevices(); ++i)
    {
        if (m_robot.m_actuators.hasFailed(i))
        {
            m_robot.m_actuators[i].disable(m_robot);
        }
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::write(Seconds p_dt)
{
    if (!m_backend || m_stage != Stage::ACTIVE)
    {
        return;
    }
    // The link is back, and no read has said yet where the robot is.
    bool const unread =
        m_link == Link::LOST && !m_simulated && m_backend->health().ok;
    if (unread || m_unchecked || m_link == Link::BLIND ||
        m_link == Link::REFUSED)
    {
        // The only target known is the one of before the loss, or of a machine
        // that is not the right one, or not known: none is better.
        m_backend->standBy(*m_io, p_dt);
        return;
    }
    if (m_link != Link::UP && !m_simulated)
    {
        // The program may still give commands: they do not go out.
        m_robot.m_joints.holdAt(m_held);
    }
    m_backend->write(*m_io, p_dt);
}

// -----------------------------------------------------------------------------
void RobotRuntime::read(Seconds p_dt)
{
    std::optional<Seconds> clock;
    if (m_backend)
    {
        m_backend->read(*m_io);
        takeMeasuredBase();
        clock = m_backend->time();
    }
    checkHealth();
    checkMotors();
    // The backend gives the clock when it has one (simulated time, hardware
    // stamp); without one, the robot counts the steps.
    m_time = clock ? *clock : m_time + p_dt;
    m_robot.updateKinematics();
}

// -----------------------------------------------------------------------------
void RobotRuntime::checkHealth()
{
    m_health = m_backend ? m_backend->health() : RobotBackend::Health{};
    bool const lost = !m_health.ok;
    if (m_simulated)
    {
        // Nobody can be hurt by a simulator: its link comes back alone.
        if (lost != (m_link == Link::LOST))
        {
            setLink(lost ? Link::LOST : Link::UP);
        }
        return;
    }
    if (lost)
    {
        loseLink();
        return;
    }
    JointSet& joints = m_robot.m_joints;
    switch (m_link)
    {
        case Link::UP:
            return;
        case Link::REFUSED:
            m_health = { false, WRONG_MACHINE };
            return;
        case Link::WAITING:
            break;
        case Link::LOST:
        case Link::BLIND:
            // The arm may have moved meanwhile: it does not go back to the
            // target it had before the loss. What is held is checked first.
            JointSet::Measured const found = joints.holdMeasured();
            if (found.placement != JointSet::Placement::GOOD)
            {
                m_link = Link::BLIND;
                m_health = { false, JointSet::describe(found.placement) };
                joints.forgetMeasures(); // The next read gives new ones.
                return;
            }
            std::ranges::copy(joints.m_positions, m_held.begin());
            m_link = Link::WAITING;
            break;
    }
    m_health = { false, TO_ACKNOWLEDGE };
}

// -----------------------------------------------------------------------------
void RobotRuntime::loseLink()
{
    JointSet& joints = m_robot.m_joints;
    if (m_link == Link::UP)
    {
        for (JointId id = 0; id < joints.countJoints(); ++id)
        {
            // The last reading may be the one that failed.
            double const position = joints.m_positions[id];
            m_held[id] =
                std::isfinite(position) ? position : joints.m_targets[id];
        }
        setLink(Link::LOST);
    }
    m_link = Link::LOST;
    joints.forgetMeasures(); // Old ones do not say where it is.
}

// -----------------------------------------------------------------------------
void RobotRuntime::setLink(Link p_link)
{
    // Lost: the actuators are failed resources, so the next secure puts
    // them in their safe state and the skills see a fault. Up: the fault
    // of the link ends; a fault of another cause on the same actuator stays.
    m_link = p_link;
    bool const up = p_link == Link::UP;
    m_health = up ? RobotBackend::Health{} : m_health;
    m_unchecked = m_unchecked && !up;
    ResourceManager& resources = *m_robot.m_resources;
    ActuatorSet const& actuators = m_robot.m_actuators;
    for (std::size_t i = 0; i < actuators.countDevices(); ++i)
    {
        ResourceId const id = actuators.resource(i);
        if (up)
        {
            resources.restore(id, FaultCause::LINK);
        }
        else
        {
            resources.fail(id, FaultCause::LINK);
        }
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::checkMotors()
{
    JointSet const& joints = m_robot.m_joints;
    bool const fault = std::ranges::any_of(
        joints.m_faults, [](char const* p_why) { return p_why[0] != '\0'; });
    if (!fault && !m_motor_fault)
    {
        return;
    }
    m_motor_fault = fault;

    // An actuator is in fault when one of its motors is. Only the narrowest
    // actuator of the joint: a broken head does not release the arms.
    ActuatorSet const& actuators = m_robot.m_actuators;
    for (std::size_t i = 0; i < actuators.countDevices(); ++i)
    {
        ResourceId const id = actuators.resource(i);
        bool broken = false;
        for (JointId joint = 0; joint < joints.countJoints(); ++joint)
        {
            broken = broken || (joints.hasFault(joint) &&
                                joints.findNarrowestGuard(joint) == id);
        }
        if (broken)
        {
            m_robot.m_resources->fail(id, FaultCause::MOTOR);
        }
        else
        {
            m_robot.m_resources->restore(id, FaultCause::MOTOR);
        }
    }
}

// -----------------------------------------------------------------------------
void RobotRuntime::sense()
{
    m_motion_monitor.update(m_robot.m_joints, m_time);

    for (std::size_t i = 0; i < m_robot.m_sensors.countDevices(); ++i)
    {
        if (m_robot.m_sensors.isAvailable(i))
        {
            m_robot.m_sensors[i].update(*this, m_time);
        }
        else
        {
            m_robot.m_sensors[i].invalidate();
        }
    }
}

} // namespace robotik
