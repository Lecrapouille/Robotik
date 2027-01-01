// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// The only file of RobotIK that includes Ruckig.

#include "runtime/Robot/Motion/TimeLaw.hpp"

#include <ruckig/ruckig.hpp>

#include <string>

namespace robotik::detail
{

// ****************************************************************************
//! The time law of Ruckig, with any number of joints.
// ****************************************************************************
class RuckigLaw final: public TimeLaw
{
public:

    // ------------------------------------------------------------------------
    explicit RuckigLaw(std::size_t p_joints)
        : m_joints(p_joints),
          m_otg(p_joints),
          m_input(p_joints),
          m_trajectory(p_joints)
    {
    }

    // ------------------------------------------------------------------------
    Result<Seconds> plan(TimeLawInput const& p_input) override
    {
        // The vectors have their size: these copies allocate nothing.
        ruckig::InputParameter<ruckig::DynamicDOFs>& input = m_input;
        input.current_position = p_input.from.position;
        input.current_velocity = p_input.from.velocity;
        input.current_acceleration = p_input.from.acceleration;
        input.target_position.assign(p_input.goal.begin(), p_input.goal.end());
        input.target_velocity.assign(m_joints, 0.0);
        input.target_acceleration.assign(m_joints, 0.0);
        input.max_velocity.assign(p_input.velocity.begin(),
                                  p_input.velocity.end());
        input.max_acceleration.assign(p_input.acceleration.begin(),
                                      p_input.acceleration.end());
        input.max_jerk.assign(p_input.jerk.begin(), p_input.jerk.end());
        input.minimum_duration = {};
        if (p_input.minimum_duration)
        {
            input.minimum_duration = p_input.minimum_duration->value();
        }
        ruckig::Result const result = m_otg.calculate(input, m_trajectory);
        if (result != ruckig::Result::Working &&
            result != ruckig::Result::Finished)
        {
            return failure("the time law cannot be computed (error " +
                           std::to_string(static_cast<int>(result)) + ")");
        }
        return Seconds(m_trajectory.get_duration());
    }

    // ------------------------------------------------------------------------
    void at(Seconds p_time, MotionState& p_state) const override
    {
        m_trajectory.at_time(p_time.value(),
                             p_state.position,
                             p_state.velocity,
                             p_state.acceleration);
    }

private:

    //! Number of joints.
    std::size_t m_joints;
    //! The planner, with its memory.
    ruckig::Ruckig<ruckig::DynamicDOFs> m_otg;
    //! What it reads.
    ruckig::InputParameter<ruckig::DynamicDOFs> m_input;
    //! The planned trajectory.
    ruckig::Trajectory<ruckig::DynamicDOFs> m_trajectory;
};

// ----------------------------------------------------------------------------
std::unique_ptr<TimeLaw> makeRuckigLaw(std::size_t p_joints)
{
    return std::make_unique<RuckigLaw>(p_joints);
}

} // namespace robotik::detail
