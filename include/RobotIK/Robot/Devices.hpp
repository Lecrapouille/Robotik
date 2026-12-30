// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Devices.hpp
//! Owns the sensors or the devices that act on one robot.
//!
//! Each device is a named resource; see doc/reference/glossary.md. A skill
//! reserves the camera through it. A fault on the same resource makes the
//! camera unavailable.
//!
//! @par Contract
//! - Promises: each device is a resource named @c <robot id>.<device name>
//!   (@ref resourceName), so two robots may both have a @c camera; a
//!   failed resource stops its device at the next step.
//! - Expects: device names are unique on one robot.
//! - Errors: a duplicated name throws @c std::invalid_argument.
// ****************************************************************************

#pragma once

#include "RobotIK/Common/Raise.hpp"
#include "RobotIK/Common/Result.hpp"
#include "RobotIK/Robot/Resources.hpp"

#include "Compages/Core/NotCopiable.hpp"

#include <concepts>
#include <memory>
#include <ranges>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

namespace robotik
{

class Actuator;
class Robot;
class RobotRuntime;

// ----------------------------------------------------------------------------
//! @return The id of @p_robot (@ref Robot::getId): the first part of the
//!   resource names of its devices. Defined with @ref Robot, which this
//!   header cannot include.
// ----------------------------------------------------------------------------
[[nodiscard]] std::string const& robotIdOf(Robot const& p_robot);

// ****************************************************************************
//! The devices of a robot: find, read, command; only the runtime adds one.
//!
//! Why: a skill must not grow a camera nor a gripper: a real robot does not
//! change because a program asks. So @c add is private: @ref RobotRuntime
//! calls it (@ref RobotRuntime::addSensor, @ref RobotRuntime::addActuator),
//! a skill gets the set from @ref Robot and only finds and uses.
//!
//! Each device is a resource (see doc/reference/glossary.md: "Resource")
//! named after its robot: the camera @c wrist_camera of the robot @c left is
//! the resource @c left.wrist_camera. A skill that needs the camera reserves
//! @ref getResource, and a fault on @c left.wrist_camera stops it. A
//! scenario may write the short name @c wrist_camera when one robot only
//! has it (@ref ResourceManager::find).
//!
//! Skills can read this list, but only the robot runtime can add devices. A @c
//! friend declaration grants that one operation without introducing another
//! public class.
//!
//! @code
//! auto& camera = runtime.addSensor<robotik::Camera>("wrist_camera", config);
//! auto* gripper = robot.getActuators().findFirst<robotik::VacuumGripper>();
//! auto const* imu = robot.findSensor<robotik::Imu>("imu");
//! @endcode
//!
//! @tparam Base @ref Sensor or @ref Actuator.
// ****************************************************************************
template <typename Base>
class DeviceSet final: private compages::NotCopiable
{
    // The runtime alone adds a device (see the class comment).
    friend class RobotRuntime;

public:

    // -------------------------------------------------------------------------
    //! @param p_robot Robot carrying the devices (given to their @c bind).
    //! @param p_resources Manager receiving one resource per device.
    // -------------------------------------------------------------------------
    DeviceSet(Robot& p_robot, ResourceManager& p_resources)
        : m_robot(p_robot), m_resources(p_resources)
    {
    }

    DeviceSet(DeviceSet&&) = delete;
    DeviceSet& operator=(DeviceSet&&) = delete;

    // -------------------------------------------------------------------------
    //! Finds a device by its name and its type: the usual way, when the
    //! world file names the device.
    //! @tparam T Expected device type.
    //! @param p_name Device name.
    //! @return The device, or null when absent or of another type.
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] T* find(std::string_view p_name)
    {
        return dynamic_cast<T*>(find(p_name));
    }

    // -------------------------------------------------------------------------
    //! @copydoc find(std::string_view)
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] T const* find(std::string_view p_name) const
    {
        return dynamic_cast<T const*>(find(p_name));
    }

    // -------------------------------------------------------------------------
    //! Finds the first device of a type: for a robot that has one of them
    //! (one gripper, one speaker), so the code does not repeat its name.
    //! @tparam T Wanted device type.
    //! @return The first device of type @p T, or null.
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] T* findFirst()
    {
        return const_cast<T*>(std::as_const(*this).template findFirst<T>());
    }

    // -------------------------------------------------------------------------
    //! @copydoc findFirst()
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] T const* findFirst() const
    {
        for (auto const& device : m_devices)
        {
            if (auto const* found = dynamic_cast<T const*>(device.get()))
            {
                return found;
            }
        }
        return nullptr;
    }

    // -------------------------------------------------------------------------
    //! Walks the devices of a type, in the order they were added.
    //! @code
    //! for (robotik::VacuumGripper& cup : actuators.each<robotik::VacuumGripper>())
    //!     cup.setSuction(false);
    //! @endcode
    //! @tparam T Wanted device type.
    //! @return A view on the set, which must outlive it; nothing is copied nor
    //!   allocated. In the cycle, prefer a device found once: each one is
    //!   compared to the type at every walk.
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] auto each()
    {
        return m_devices |
               std::views::transform(
                   [](auto const& p_device)
                   { return dynamic_cast<T*>(p_device.get()); }) |
               std::views::filter([](T const* p_device)
                                  { return p_device != nullptr; }) |
               std::views::transform([](T* p_device) -> T&
                                     { return *p_device; });
    }

    // -------------------------------------------------------------------------
    //! @copydoc each()
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] auto each() const
    {
        return m_devices |
               std::views::transform(
                   [](auto const& p_device)
                   { return dynamic_cast<T const*>(p_device.get()); }) |
               std::views::filter([](T const* p_device)
                                  { return p_device != nullptr; }) |
               std::views::transform([](T const* p_device) -> T const&
                                     { return *p_device; });
    }

    // -------------------------------------------------------------------------
    //! Finds a device by its name, whatever its type.
    //! @param p_name Device name.
    //! @return The device, or null.
    // -------------------------------------------------------------------------
    [[nodiscard]] Base* find(std::string_view p_name)
    {
        return const_cast<Base*>(std::as_const(*this).find(p_name));
    }

    // -------------------------------------------------------------------------
    //! @copydoc find(std::string_view)
    // -------------------------------------------------------------------------
    [[nodiscard]] Base const* find(std::string_view p_name) const
    {
        for (auto const& device : m_devices)
        {
            if (device->getName() == p_name)
            {
                return device.get();
            }
        }
        return nullptr;
    }

    // -------------------------------------------------------------------------
    //! Gives a device by its place in the list, for code that walks all the
    //! devices.
    //! @param p_index Index in the order the devices were added, below
    //!   @ref countDevices.
    //! @return The device.
    // -------------------------------------------------------------------------
    [[nodiscard]] Base& operator[](std::size_t p_index)
    {
        return *m_devices[p_index];
    }

    // -------------------------------------------------------------------------
    //! @copydoc operator[](std::size_t)
    // -------------------------------------------------------------------------
    [[nodiscard]] Base const& operator[](std::size_t p_index) const
    {
        return *m_devices[p_index];
    }

    // -------------------------------------------------------------------------
    //! @param p_index Index of the device, below @ref countDevices.
    //! @return False when the resource of the device has failed: the device
    //!   is in its safe state and gives no reading.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isAvailable(std::size_t p_index) const
    {
        return m_resources.isAvailable(m_ids[p_index]);
    }

    // -------------------------------------------------------------------------
    //! Same, for a device of this set.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool isAvailable(Base const& p_device) const
    {
        return m_resources.isAvailable(getResource(p_device));
    }

    // -------------------------------------------------------------------------
    //! @param p_index Index of the device, below @ref countDevices.
    //! @return True when the resource of the device itself has failed
    //!   (@ref ResourceManager::hasFailed): the device goes to its safe state.
    // -------------------------------------------------------------------------
    [[nodiscard]] bool hasFailed(std::size_t p_index) const
    {
        return m_resources.hasFailed(m_ids[p_index]);
    }

    // -------------------------------------------------------------------------
    //! @param p_index Index of the device, below @ref countDevices.
    //! @return The resource of the device, to reserve it or fail it without
    //!   a search by name.
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceId getResource(std::size_t p_index) const
    {
        return m_ids[p_index];
    }

    // -------------------------------------------------------------------------
    //! Gives the resource of a device of this set: a skill reserves it to
    //! use the device alone.
    //! @code
    //! if (auto const* group = actuators.findFirst<robotik::JointGroup>())
    //!     arm.push_back({ actuators.getResource(*group) });
    //! @endcode
    //! @param p_device A device of this set.
    //! @return Its resource.
    //! @throws std::logic_error when @p_device is not in this set (a device
    //!   of another robot: a mistake in the code).
    // -------------------------------------------------------------------------
    [[nodiscard]] ResourceId getResource(Base const& p_device) const
    {
        for (std::size_t i = 0; i < m_devices.size(); ++i)
        {
            if (m_devices[i].get() == &p_device)
            {
                return m_ids[i];
            }
        }
        raise<std::logic_error>("Device '" + p_device.getName() +
                               "' is not a device of this robot");
    }

    // -------------------------------------------------------------------------
    //! Reserve the first device of a required kind when registering a skill.
    //! Use getResource(device) for a specific device among several of one kind.
    //! @throws std::invalid_argument if the robot lacks this kind of device.
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T>
    [[nodiscard]] ResourceId requireFirstResource() const
    {
        if (auto const* device = findFirst<T>())
        {
            return getResource(*device);
        }
        raise<std::invalid_argument>("No device of the required type on robot '" +
                                     robotIdOf(m_robot) + "'");
    }

    // -------------------------------------------------------------------------
    //! @return The number of devices: the indexes go from 0 to this number
    //!   minus one.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::size_t countDevices() const
    {
        return m_devices.size();
    }

private:

    // -------------------------------------------------------------------------
    //! Builds a device in place and registers its resource. A device with a
    //! @c bind(Robot&) method is bound to the robot.
    //! @tparam T Concrete device type.
    //! @param p_args Arguments of the constructor of @p T (name first).
    //! @return The new device, owned by the set.
    //! @throws std::invalid_argument on a duplicated name, or when its
    //!   @c bind fails (an unknown joint or link); the set is unchanged.
    // -------------------------------------------------------------------------
    template <std::derived_from<Base> T, typename... Args>
    T& add(Args&&... p_args)
    {
        auto device = std::make_unique<T>(std::forward<Args>(p_args)...);
        if (find(device->getName()) != nullptr)
        {
            raise<std::invalid_argument>("Duplicated device '" +
                                        device->getName() + "'");
        }
        // The device is in the set, with its resource, before bind: an actuator
        // guards its joints with it.
        T& added = *device;
        m_ids.push_back(m_resources.add(
            resourceName(robotIdOf(m_robot), device->getName())));
        m_devices.push_back(std::move(device));
        if constexpr (std::is_same_v<Base, Actuator>)
        {
            // Keep the type dependent until the compiler checks friendship
            // for DeviceSet<Actuator>. The sensor specialization has no access.
            Base& actuator = added;
            actuator.m_resources = &m_resources;
            actuator.m_resource = m_ids.back();
        }
        if constexpr (requires { added.bind(m_robot); })
        {
            if (Result<void> const bound = added.bind(m_robot); !bound)
            {
                m_devices.pop_back();
                m_ids.pop_back();
                raise<std::invalid_argument>(bound.error());
            }
        }
        return added;
    }

private:

    //! Robot carrying the devices.
    Robot& m_robot;
    //! Manager of the device resources.
    ResourceManager& m_resources;
    //! Devices, in insertion order.
    std::vector<std::unique_ptr<Base>> m_devices;
    //! Resource of each device, aligned with @ref m_devices.
    std::vector<ResourceId> m_ids;
};

} // namespace robotik
