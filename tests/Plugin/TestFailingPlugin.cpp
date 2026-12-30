// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// A plugin that fails while it runs. It is compiled into the test program, as
// the web page does with its plugins.
#define ROBOTIK_PLUGIN_LIBRARY "librobotik_failing_test.so"

#include "main.hpp"

#include "RobotIK/Simulation/Package/Play.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"

#include <filesystem>
#include <stdexcept>
#include <string>

using namespace robotik::literals;

//! Fails in its second update, or refuses to start.
class FailingPlugin final: public robotik::Plugin
{
public:

    // -----------------------------------------------------------------------------
    static robotik::PluginInfo describe()
    {
        return { .id = "robotik.failing_test" };
    }

    // -----------------------------------------------------------------------------
    void setup(robotik::Host&, std::string_view p_scenario) override
    {
        m_refuses = p_scenario == "start";
        m_updates = 0;
    }

    // -----------------------------------------------------------------------------
    void start(robotik::Host&) override
    {
        if (m_refuses)
        {
            throw std::runtime_error("the policy file is missing");
        }
    }

    // -----------------------------------------------------------------------------
    void update(robotik::Host&, robotik::Seconds) override
    {
        if (++m_updates == 2)
        {
            throw std::runtime_error("the policy gave no number");
        }
    }

private:

    bool m_refuses = false;
    int m_updates = 0;
};

// -----------------------------------------------------------------------------
ROBOTIK_EXPORT_PLUGIN(FailingPlugin)

// -----------------------------------------------------------------------------
//! A scenario of the package of the failing plugin.
static std::filesystem::path scenario(std::string const& p_name)
{
    return repoFile("tests/Plugin/fixtures/failing/scenarios/" + p_name +
                    ".scenario.yaml");
}

// -----------------------------------------------------------------------------
TEST(FailingPlugin, AnUpdateThatFailsEndsTheRunAndSaysWhy)
{
    auto const simulation =
        robotik::require(robotik::Simulation::openPlugin(scenario("update")));
    simulation->step(0.01_s);
    EXPECT_FALSE(simulation->finished());
    EXPECT_TRUE(simulation->error().empty());

    simulation->step(0.01_s);
    EXPECT_EQ(simulation->outcome(),
              robotik::Simulation::Outcome::PluginFailed);
    EXPECT_EQ(simulation->error(), "the policy gave no number");
    // Its assertion holds, and the run does not pass all the same.
    EXPECT_FALSE(simulation->passed());
    EXPECT_EQ(robotik::captureRun(*simulation, "case", {}).error,
              "the policy gave no number");

    // The world may go on; the plugin is left alone, and a reset starts again.
    simulation->step(0.01_s);
    EXPECT_NEAR(simulation->time().value(), 0.03, 1e-9);
    simulation->reset();
    EXPECT_TRUE(simulation->error().empty());
    EXPECT_FALSE(simulation->finished());
}

// -----------------------------------------------------------------------------
TEST(FailingPlugin, APluginThatRefusesToStartIsAMessage)
{
    auto const opened = robotik::Simulation::openPlugin(scenario("start"));
    ASSERT_FALSE(opened);
    EXPECT_NE(opened.error().find("the policy file is missing"),
              std::string::npos)
        << opened.error();
}
