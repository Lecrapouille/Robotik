/**
 * @file RobotViewerApplication.hpp
 * @brief Robot viewer application class for the 3D viewer.
 *
 * Copyright (c) 2025 Quentin Quadrat <lecrapouille@gmail.com>
 * distributed under MIT License
 * @see https://github.com/Lecrapouille/Robotik
 */

#pragma once

#include "Viewer/Application.hpp"
#include "Viewer/OpenGLWindow.hpp"
#include "Viewer/RobotViewer.hpp"

namespace robotik::viewer
{

class OpenGLWindow;

// ****************************************************************************
//! \brief Robot viewer application that inherits from Application.
// ****************************************************************************
class RobotViewerApplication: public Application
{
public:

    // ************************************************************************
    //! \brief Configuration for the application.
    // ************************************************************************
    struct Configuration
    {
        //! Window width in pixels
        size_t window_width = 1024;
        //! Window height in pixels
        size_t window_height = 768;
        //! Window title
        std::string window_title = "Robot Viewer";
        //! Target frame rate in FPS
        size_t target_fps = 60;
        //! Target physics update rate in Hz
        size_t target_physics_hz = 15;
    };

    // ----------------------------------------------------------------------------
    //! \brief Constructor.
    // ----------------------------------------------------------------------------
    explicit RobotViewerApplication(Configuration& p_config);

    // ----------------------------------------------------------------------------
    //! \brief Destructor.
    // ----------------------------------------------------------------------------
    ~RobotViewerApplication() override;

    // ----------------------------------------------------------------------------
    //! \brief Run the application with the given configuration.
    //! \return true if the application was run successfully, false otherwise.
    // ----------------------------------------------------------------------------
    bool run();

    // ----------------------------------------------------------------------------
    //! \brief Set the title of the application.
    //! \param p_title The title of the application.
    // ----------------------------------------------------------------------------
    void setTitle(std::string const& p_title) override;

private:

    // ----------------------------------------------------------------------------
    //! \brief Check if the application should close.
    //! \return true if the application should close, false otherwise.
    // ----------------------------------------------------------------------------
    bool isHalting() const override;

    // ----------------------------------------------------------------------------
    //! \brief Initialize the application. Called once at startup.
    //! \return true if initialization was successful, false otherwise.
    // ----------------------------------------------------------------------------
    bool onSetup() override;

    // ----------------------------------------------------------------------------
    //! \brief Cleanup the application. Called once at shutdown.
    // ----------------------------------------------------------------------------
    void onCleanup() override;

    // ----------------------------------------------------------------------------
    //! \brief Render the application. Called every frame.
    // ----------------------------------------------------------------------------
    void onDraw() override;

    // ----------------------------------------------------------------------------
    //! \brief Update the application logic. Called every frame.
    //! \param dt Delta time in seconds since last frame.
    // ----------------------------------------------------------------------------
    void onUpdate(float const dt) override;

    // ----------------------------------------------------------------------------
    //! \brief Handle events. Called every frame.
    // ----------------------------------------------------------------------------
    void onHandleEvents() override;

    // ----------------------------------------------------------------------------
    //! \brief Update physics simulation. Called at fixed time intervals.
    //! \param dt Fixed delta time for physics simulation.
    // ----------------------------------------------------------------------------
    void onPhysicUpdate(float const dt) override;

    // ----------------------------------------------------------------------------
    //! \brief Update the FPS.
    //! \param p_fps Current FPS value.
    // ----------------------------------------------------------------------------
    void onFPSUpdated(size_t const p_fps) override;

    // ----------------------------------------------------------------------------
    //! \brief Handle window resize event.
    //! \param width New window width.
    //! \param height New window height.
    // ----------------------------------------------------------------------------
    void onWindowResize(int width, int height);

    // ----------------------------------------------------------------------------
    //! \brief Handle key event.
    //! \param key Key code.
    //! \param scancode Scan code.
    //! \param action Action (press, release, repeat).
    //! \param mods Modifier keys.
    // ----------------------------------------------------------------------------
    void onKeyInput(int key, int scancode, int action, int mods);

    // ----------------------------------------------------------------------------
    //! \brief Handle mouse button event.
    //! \param button Mouse button.
    //! \param action Action (press, release).
    //! \param mods Modifier keys.
    // ----------------------------------------------------------------------------
    void onMouseButton(int button, int action, int mods);

    // ----------------------------------------------------------------------------
    //! \brief Handle cursor position event.
    //! \param xpos Cursor x position.
    //! \param ypos Cursor y position.
    // ----------------------------------------------------------------------------
    void onCursorPos(double xpos, double ypos);

    // ----------------------------------------------------------------------------
    //! \brief Handle scroll event.
    //! \param xoffset Scroll x offset.
    //! \param yoffset Scroll y offset.
    // ----------------------------------------------------------------------------
    void onScroll(double xoffset, double yoffset);

private:

    //! \brief Configuration for the application.
    Configuration& m_config;
    //! \brief OpenGL viewer.
    OpenGLWindow m_window;
    //! \brief Robot viewer.
    RobotViewer m_robot_viewer;
    //! \brief Title of the application.
    std::string m_title;
    //! \brief FPS of the application.
    size_t m_fps = 0;
};

} // namespace robotik::viewer