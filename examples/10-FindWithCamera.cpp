// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file 10-FindWithCamera.cpp
//! Find a blue cube in the picture of a camera and calculate its position.
//!
//! In lesson 8 the program asked the simulator where the cube was. A robot
//! cannot do that. Here a camera on the wrist sees the cube, and the program
//! goes from a pixel to a point on the table.
//!
//! The picture is drawn with OpenGL, without a window (EGL). It is written in a
//! PPM file. Give a folder as argument to choose where the file goes.
// ****************************************************************************

#include "RobotIK/Robot/Sensors/Camera.hpp"
#include "RobotIK/Simulation/Package/Simulation.hpp"
#include "RobotIK/Simulation/Scenario/World.hpp"
#include "RobotIK/Viewer/OffscreenGpu.hpp"
#include "RobotIK/Viewer/RenderedScene.hpp"

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>

using namespace robotik::literals;

//! `arm_6axis_camera` is the arm with a camera on its wrist. Its tool points
//! down, so the camera sees the table. The cube has a side of 4 cm.
static constexpr char const* ARM_AND_CUBE = R"(
entities:
  - { id: arm, use: robotik.robots.generic.arm6.arm_6axis_camera }
  - id: blue_cube
    type: prop
    shape: { type: box, size: [0.04, 0.04, 0.04] }
    color: [0.1, 0.2, 0.9]
    pose: { position: [0.45, 0.10, 0.02] }
)";

// -----------------------------------------------------------------------------
//! Writes a picture in a PPM file: a short text, then the bytes of the pixels.
static void save(robotik::Image const& p_image, std::filesystem::path const& p_file)
{
    std::ofstream file(p_file, std::ios::binary);
    file << "P6\n" << p_image.width() << ' ' << p_image.height() << "\n255\n";
    file.write(reinterpret_cast<char const*>(p_image.data()),
               static_cast<std::streamsize>(p_image.bytes().size()));
}

// -----------------------------------------------------------------------------
int main(int p_argc, char* p_argv[])
{
    try
    {
        // Step 1: start OpenGL without a window, then open the simulation.
        robotik::OffscreenGpu gpu = robotik::require(robotik::OffscreenGpu::open());
        std::unique_ptr<robotik::Simulation> simulation =
            robotik::require(robotik::Simulation::openWorld(
                robotik::require(robotik::parseWorld(ARM_AND_CUBE))));

        // Step 2: the simulation has no picture by itself. A view draws the scene
        // for the cameras of the robot. Attach it before the first step.
        // On a real robot, a camera driver takes its place (see FrameSource).
        robotik::RenderedScene view(simulation->world());
        view.attach(simulation->feed());

        // Step 3: wait for the first picture. The camera takes 15 per second.
        robotik::Camera const& camera =
            simulation->cell().robot().requireSensor<robotik::Camera>("wrist_camera");
        for (int tick = 0; tick < 100 && !camera.frame().valid; ++tick)
        {
            simulation->step(0.01_s);
        }
        robotik::CameraFrame const& frame = camera.frame();
        if (!frame.valid)
        {
            std::cerr << "No picture after 1 s\n";
            return EXIT_FAILURE;
        }
        std::filesystem::path const folder =
            p_argc == 2 ? std::filesystem::path(p_argv[1])
                        : std::filesystem::temp_directory_path();
        std::filesystem::path const file = folder / "wrist_camera.ppm";
        save(frame.rgb, file);

        // Step 4: find the blue pixels and calculate their centre. The camera also
        // sees the wrist of the arm, with an orange ring: choose for the object a
        // colour that the robot does not have. A colour is a weak criterion: the
        // demos use a neural network for a cup or a face.
        double sum_x = 0.0;
        double sum_y = 0.0;
        int count = 0;
        frame.rgb.forEachPixel<robotik::Rgb8>(
            [&](std::uint32_t p_x, std::uint32_t p_y, robotik::Rgb8 const& p_pixel)
            {
                if (p_pixel.blue > 80 && p_pixel.blue > 2 * p_pixel.red &&
                    p_pixel.blue > 2 * p_pixel.green)
                {
                    sum_x += p_x;
                    sum_y += p_y;
                    ++count;
                }
            });
        if (count < 20)
        {
            std::cerr << "The camera does not see the cube (" << count
                      << " blue pixels), see " << file.string() << '\n';
            return EXIT_FAILURE;
        }

        // Step 5: a pixel gives a direction, not a distance. `ray` calculates
        // this direction from the geometry of the lens. The frame knows where
        // the camera was when it took the picture: use this pose, not the pose
        // of now, because the arm can move.
        robotik::Vector3 const origin = frame.pose.position;
        robotik::Vector3 const direction =
            frame.pose.rotation *
            frame.intrinsics.ray(sum_x / count + 0.5, sum_y / count + 0.5);

        // Step 6: follow the direction down to the top of the cube, at 4 cm. This
        // height is known. Without it, use a camera that measures the depth.
        double const length = (0.04 - origin.z) / direction.z;
        robotik::Vector3 const seen = origin + direction * length;

        // Step 7: compare with the truth, for this check only.
        robotik::Vector3 const truth =
            simulation->cell().requirePose("blue_cube").position;
        double const error =
            robotik::distance(seen, robotik::Vector3(truth.x, truth.y, 0.04)).value();
        std::cout << count << " blue pixels, cube seen at x " << seen.x << " m, y "
                  << seen.y << " m, error " << error * 1000.0 << " mm\n"
                  << "Picture: " << file.string() << '\n';
        return error < 0.02 ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    catch (std::exception const& p_error)
    {
        std::cerr << p_error.what() << '\n';
        return EXIT_FAILURE;
    }
}
