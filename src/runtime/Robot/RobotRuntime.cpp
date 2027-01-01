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

namespace robotik
{

//! Why a robot whose link works does not move (@ref RobotBackend::Health::why).
static constexpr char const* NO_POSITION = "a joint has no valid position";
static constexpr char const* WRONG_MACHINE =
    "the machine is not the one expected";
static constexpr char const* OUT_OF_LIMITS = "a joint is outside its limits";
static constexpr char const* TO_ACKNOWLEDGE =
    "the link is back: look at the robot, then acknowledge";

// -----------------------------------------------------------------------------
RobotRuntime::~RobotRuntime() = default;

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::prepare()
{
    if (m_stage != Stage::CONFIGURED)
    {
        return {};
    }
    m_motion_meter.reserve(m_robot.m_joints.countJoints());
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
    ROBOTIK_TRY(checkIdentity());
    // Without power first: a wrong robot is refused before it can move, and the
    // drives start with the position that they must hold.
    ROBOTIK_TRY(synchronize());
    if (m_backend && !m_backend->activate(*m_io))
    {
        // Not started: the steps move nothing, the health says why.
        m_health = m_backend->health();
        if (m_health.ok || m_health.why == nullptr || *m_health.why == '\0')
        {
            m_health = { false, "its driver refused and gave no reason" };
        }
        return failure("robot '" + m_robot.id() +
                       "' did not start: " + m_health.why);
    }
    // Again with power: an arm moves a little when its brakes open.
    Result<void> held = synchronize();
    if (held && !m_simulated && !m_backend->health().ok)
    {
        m_health = m_backend->health();
        held = Result<void>(failure("robot '" + m_robot.id() +
                                    "' did not start: " + m_health.why));
    }
    if (!held)
    {
        m_backend->deactivate(*m_io);
        return held;
    }
    if (!m_simulated)
    {
        m_health = {};
        if (m_link_lost)
        {
            setLinkLost(false); // To start the robot again is to acknowledge.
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
    std::vector<double> offsets(joints.countJoints(), 0.0);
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
Result<void> RobotRuntime::checkIdentity()
{
    if (!m_backend)
    {
        return {};
    }
    std::string const who = "robot '" + m_robot.id() + "' did not start: ";
    if (m_simulated)
    {
        if (m_calibration)
        {
            return failure(who + "a simulator has no encoder to calibrate");
        }
        return {};
    }
    RobotBackend::Identity const machine = m_backend->identity();
    std::string const& model = m_robot.model().name;
    if (!machine.model.empty() && machine.model != model)
    {
        m_health = { false, WRONG_MACHINE };
        return failure(who + "the machine is a '" + machine.model +
                       "', the program is for '" + model + "'");
    }
    if (m_calibration && !m_calibration->serial.empty() &&
        machine.serial != m_calibration->serial)
    {
        m_health = { false, WRONG_MACHINE };
        return failure(who + "the calibration is for the machine '" +
                       m_calibration->serial + "', " +
                       (machine.serial.empty()
                            ? "and this one does not give its number"
                            : "this one is '" + machine.serial + "'"));
    }
    return {};
}

// -----------------------------------------------------------------------------
JointId RobotRuntime::findOutside() const
{
    JointSet const& joints = m_robot.m_joints;
    for (JointId id = 0; id < joints.countJoints(); ++id)
    {
        double const margin = joints.isPrismatic(id) ? 0.005 : 0.05;
        auto const [lower, upper] = joints.range(id);
        double const position = joints.position(id);
        // Without limits in the model, both are zero or infinite.
        bool const bounded = lower < upper;
        if (bounded &&
            (position < lower - margin || position > upper + margin))
        {
            return id;
        }
    }
    return NO_JOINT;
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::synchronize()
{
    // A simulator puts the robot where the program says: nothing to learn.
    if (m_simulated)
    {
        return {};
    }
    JointSet& joints = m_robot.m_joints;
    std::string const who = "robot '" + m_robot.id() + "' did not start: ";
    joints.forgetMeasures();
    m_backend->read(*m_io);
    takeMeasuredBase();
    if (JointId const wrong = joints.holdMeasured(); wrong != NO_JOINT)
    {
        // A lost link says more than a position that is missing.
        m_health = m_backend->health();
        if (!m_health.ok)
        {
            return failure(who + m_health.why);
        }
        m_health = { false, NO_POSITION };
        return failure(who + "joint '" + joints.name(wrong) +
                       "' has no valid position");
    }
    if (JointId const outside = findOutside(); outside != NO_JOINT)
    {
        m_health = { false, OUT_OF_LIMITS };
        return failure(who + "joint '" + joints.name(outside) +
                       "' is outside its limits. Move it inside by hand, or check "
                       "that the calibration is the one of this machine");
    }
    m_robot.updateKinematics();
    return {};
}

// -----------------------------------------------------------------------------
Result<void> RobotRuntime::acknowledge()
{
    if (!m_link_lost)
    {
        return {};
    }
    auto const refuse = [this](char const* p_why)
    { return failure("robot '" + m_robot.id() + "' cannot move yet: " + p_why); };
    if (!m_link_back)
    {
        return refuse(m_health.why);
    }
    // A person may have moved the arm while it waited.
    if (m_robot.m_joints.holdMeasured() != NO_JOINT)
    {
        return refuse(NO_POSITION);
    }
    setLinkLost(false);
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
    m_link_lost = false;
    m_link_back = false;
    m_motor_fault = false;
    m_stage = Stage::CONFIGURED;
}

// -----------------------------------------------------------------------------
void RobotRuntime::plug(std::unique_ptr<RobotBackend> p_backend)
{
    m_backend = std::move(p_backend);
    m_physics = dynamic_cast<PhysicsWorld*>(m_backend.get());
    m_simulated = !m_backend || m_physics != nullptr || m_backend->isSimulated();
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
void RobotRuntime::setStartPose(Pose const& p_pose)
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
    m_motion_meter.reset();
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
    if (m_backend)
    {
        if (m_link_lost && !m_simulated)
        {
            // The program may still give commands: they do not go out.
            m_robot.m_joints.holdAt(m_held);
        }
        m_backend->write(*m_io, p_dt);
    }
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
        if (lost != m_link_lost)
        {
            setLinkLost(lost);
        }
        return;
    }
    JointSet& joints = m_robot.m_joints;
    if (lost)
    {
        if (!m_link_lost)
        {
            std::ranges::copy(joints.m_positions, m_held.begin());
            setLinkLost(true);
        }
        m_link_back = false;
        joints.forgetMeasures(); // Old ones do not say where it is.
        return;
    }
    if (!m_link_lost)
    {
        return;
    }
    if (!m_link_back)
    {
        // The arm may have moved meanwhile: it does not go back to the target
        // it had before the loss.
        if (joints.holdMeasured() != NO_JOINT)
        {
            m_health = { false, NO_POSITION };
            return;
        }
        std::ranges::copy(joints.m_positions, m_held.begin());
        m_link_back = true;
    }
    m_health = { false, TO_ACKNOWLEDGE };
}

// -----------------------------------------------------------------------------
void RobotRuntime::setLinkLost(bool p_lost)
{
    // Lost: the actuators are failed resources, so the next secure puts
    // them in their safe state and the skills see a fault. Back: the fault
    // of the link ends; a fault of another cause on the same actuator stays.
    m_link_lost = p_lost;
    m_link_back = false;
    m_health = p_lost ? m_health : RobotBackend::Health{};
    ResourceManager& resources = *m_robot.m_resources;
    ActuatorSet const& actuators = m_robot.m_actuators;
    for (std::size_t i = 0; i < actuators.countDevices(); ++i)
    {
        ResourceId const id = actuators.resource(i);
        if (p_lost)
        {
            resources.fail(id, FaultCause::LINK);
        }
        else
        {
            resources.restore(id, FaultCause::LINK);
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
    m_motion_meter.update(m_robot.m_joints, m_time);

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
