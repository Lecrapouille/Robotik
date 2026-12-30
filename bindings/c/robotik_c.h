// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file robotik_c.h
//! The C interface of RobotIK (librobotik-c.so): open a robot, a scenario or
//! a pool of learning environments, step them, and read them, from any
//! language that can call C (Python with ctypes, Rust, Julia, C#).
//!
//! Why C: a C function has one binary form on a platform, so a program in
//! another language calls it without the C++ headers, without a build per
//! version of that language, and without breaking when a C++ class of
//! RobotIK changes. The C++ API stays the reference; this file shows a small
//! part of it with plain values: numbers, arrays of double, text (some of it
//! JSON) and opaque handles.
//!
//! @par Contract
//! - Promises: no C++ exception leaves a function of this file. A function
//!   that can fail returns @ref RK_ERROR (or NULL) and keeps the reason for
//!   @ref rk_last_error, in the calling thread. A NULL handle is an error,
//!   not a crash.
//! - Expects: a handle comes from its @c rk_*_open function and is closed
//!   once by its @c rk_*_close. Arrays have the size the function says.
//!   One handle is used by one thread at a time; the pool runs its own
//!   threads inside @ref rk_pool_step.
//! - Text returned (@c char @c const*) stays valid until the next call on
//!   the same handle (or, for @ref rk_last_error, the next call in the same
//!   thread). Copy it to keep it.
//! - Not real time: these functions allocate and may run plugins. The real
//!   time core is librobotik-runtime, used from C++
//!   (doc/architecture/14-the-real-time-core.md).
//! - Desktop only: the web page has no shared library.
//!
//! @code
//! rk_robot* arm = rk_robot_open("robotik.robots.generic.arm6.robot_6axis",
//!                               1, 1, 0, NULL);
//! if (arm == NULL) { puts(rk_last_error()); return 1; }
//! rk_joint_command(arm, RK_OWNER_ROBOT, 0, RK_JOINT_POSITION, 0.8);
//! if (rk_robot_step(arm, 0.01, 100) == RK_UNHEALTHY)
//! {
//!     char const* why = NULL;
//!     rk_robot_health(arm, &why);
//!     puts(why);
//! }
//! rk_robot_close(arm);
//! @endcode
// ****************************************************************************

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(ROBOTIK_C_BUILD)
#    define RK_API __attribute__((visibility("default")))
#else
#    define RK_API
#endif

//! Version of this interface. It changes when a function is removed, or
//! when its arguments or its meaning change; a caller compares it with
//! @ref rk_api_version before its first call.
#define RK_API_VERSION 5

// ============================================================================
// Results and errors
// ============================================================================

//! What a function returns when it does not return a value of its own.
enum rk_status
{
    //! It failed: @ref rk_last_error says why. Nothing was changed, or the
    //! handle is in the state of the step that failed.
    RK_ERROR = -1,
    //! It worked.
    RK_OK = 0,
    //! The step ran, but the backend lost the robot: its actuators are in
    //! their safe state. @ref rk_robot_health says why. A lost link is a
    //! normal event on a real robot, not an error of the caller.
    RK_UNHEALTHY = 1,
};

//! Whose joints a joint function reads: a robot opened alone, or the robot
//! of a scenario.
enum rk_owner
{
    RK_OWNER_ROBOT = 0,      //!< The handle is an @ref rk_robot.
    RK_OWNER_SIMULATION = 1, //!< The handle is an @ref rk_simulation.
};

//! The command of @ref rk_joint_command.
enum rk_joint_mode
{
    RK_JOINT_POSITION = 0, //!< Go to a position (rad or m).
    RK_JOINT_VELOCITY = 1, //!< Turn at a speed (rad/s or m/s).
    RK_JOINT_EFFORT = 2,   //!< Push with an effort (N.m or N).
    RK_JOINT_HOLD = 3,     //!< Stay where it is; the value is not read.
    RK_JOINT_RELEASE = 4,  //!< No command; the value is not read.
};

//! What @ref rk_inverse_kinematics matches.
enum rk_ik_goal
{
    RK_IK_POSE = 0,        //!< Position and orientation.
    RK_IK_POSITION = 1,    //!< Position only.
    RK_IK_ORIENTATION = 2, //!< Orientation only.
};

//! A robot opened alone (C++: std::unique_ptr<RobotScene>).
typedef struct rk_robot rk_robot;
//! A scenario played in this process (C++: std::unique_ptr<Simulation>).
typedef struct rk_simulation rk_simulation;
//! Copies of a scenario as learning environments (C++: EnvironmentPool).
typedef struct rk_pool rk_pool;
//! The bodies of a robot, a scenario or a copy of a pool, with their poses:
//! what a program reads to draw them itself (@ref rk_scene_bodies). It
//! belongs to its object: never closed, valid as long as the object.
typedef struct rk_scene rk_scene;

//! Makes the 3D view of a robot, a scenario or a learning environment when
//! it is opened (C++: RenderedScene::attach on the feed of the object). This
//! library never draws: the maker comes from librobotik-viewer-c
//! (@c rkv_maker in robotik_viewer_c.h), which a program loads only when it
//! wants to see the robots. Give NULL instead of a maker for a run without a
//! view (headless).
typedef struct rk_view_maker
{
    //! Attaches a view to @p p_feed (a robotik::SceneFeed: the world, the
    //! steps and the cameras of the object being opened) and returns it, or
    //! NULL when it cannot. The view belongs to the maker side
    //! (librobotik-viewer-c): when the object closes first, the view lets go
    //! of it and draws nothing more. Both libraries come from the same
    //! RobotIK build: the C++ objects pass as void*.
    void* (*make)(void* p_feed, void* p_user);
    //! Given back to @ref make.
    void* user;
} rk_view_maker;

//! @return @ref RK_API_VERSION of the library loaded.
RK_API int rk_api_version(void);

//! @return Why the last call of this thread failed; an empty text when it
//!   did not.
RK_API char const* rk_last_error(void);

// ============================================================================
// A robot opened alone
// ============================================================================

//! Loads a robot and holds its home position.
//! @param p_model URDF file, or a model name of an asset pack
//!   ("robotik.robots.generic.arm6.robot_6axis").
//! @param p_physics 0: no physics, the joints go to their targets at once;
//!   1: MuJoCo.
//! @param p_floor 1: MuJoCo adds a floor.
//! @param p_floating 1: the base is free (a walking robot); 0: bolted.
//! @param p_view Makes the 3D view of the robot, or NULL for none.
//! @return The robot, or NULL (@ref rk_last_error).
RK_API rk_robot* rk_robot_open(char const* p_model,
                               int p_physics,
                               int p_floor,
                               int p_floating,
                               rk_view_maker const* p_view);

//! Frees the robot. NULL is allowed.
RK_API void rk_robot_close(rk_robot* p_robot);

//! Makes @p p_count control periods of @p p_dt seconds pass: the joints
//! move, the sensors read. Stops at the first period where the backend
//! loses the robot.
//! @return @ref RK_OK; @ref RK_UNHEALTHY when the backend lost the robot
//!   (see @ref rk_robot_health); @ref RK_ERROR when @p p_dt is not positive
//!   and finite (nothing moved) or a plugin sensor failed.
RK_API int rk_robot_step(rk_robot* p_robot, double p_dt, int p_count);

//! Whether the backend drives the robot, read after the last step.
//! @param p_why Receives the reason in words when it does not (empty text
//!   otherwise); may be NULL.
//! @return 1 healthy, 0 not, @ref RK_ERROR for a NULL handle.
RK_API int rk_robot_health(rk_robot* p_robot, char const** p_why);

//! @return The time of the robot (s), or NaN for a NULL handle.
RK_API double rk_robot_time(rk_robot* p_robot);

//! @return The name of the robot (from its URDF), or NULL.
RK_API char const* rk_robot_name(rk_robot* p_robot);

//! @return The frame of its tool, or NULL.
RK_API char const* rk_robot_tool(rk_robot* p_robot);

// ============================================================================
// Joints and kinematics, of a robot (RK_OWNER_ROBOT) or of the robot of a
// scenario (RK_OWNER_SIMULATION)
// ============================================================================

//! @return The number of joints, or @ref RK_ERROR.
RK_API int rk_joint_count(void* p_handle, int p_owner);

//! @return The name of joint @p p_id (0 to count - 1), or NULL.
RK_API char const* rk_joint_name(void* p_handle, int p_owner, int p_id);

//! The kind and limits of a joint.
//! @param p_out 5 values: prismatic (1) or revolute (0), lower, upper,
//!   velocity, effort (SI units).
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_joint_info(void* p_handle, int p_owner, int p_id, double* p_out);

//! The state of every joint.
//! @param p_out 4 rows of count values: positions, velocities, efforts,
//!   targets.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_joint_state(void* p_handle, int p_owner, double* p_out);

//! Commands one joint (@ref rk_joint_mode).
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_joint_command(void* p_handle,
                            int p_owner,
                            int p_id,
                            int p_mode,
                            double p_value);

//! @return 1 when the joint is within @p p_tolerance of its target, 0 when
//!   not, @ref RK_ERROR.
RK_API int rk_joint_reached(void* p_handle,
                            int p_owner,
                            int p_id,
                            double p_tolerance);

//! The pose of a frame of the robot.
//! @param p_joints One position per joint (NaN: the measured one), or NULL
//!   for the measured joints.
//! @param p_world 1: in the world; 0: in the base frame of the robot. Read
//!   only when @p p_joints is NULL.
//! @param p_out 7 values: x, y, z, qw, qx, qy, qz.
//! @return @ref RK_OK or @ref RK_ERROR (an unknown frame).
RK_API int rk_frame_pose(void* p_handle,
                         int p_owner,
                         char const* p_frame,
                         double const* p_joints,
                         int p_world,
                         double* p_out);

//! Inverse kinematics: joint positions that put @p p_frame at @p p_target.
//! @param p_target 7 values, as @ref rk_frame_pose writes them, in the base
//!   frame.
//! @param p_goal What to match (@ref rk_ik_goal).
//! @param p_seed One position per joint to start from (NaN: the measured
//!   one), or NULL.
//! @param p_out One position per joint.
//! @return 1 found, 0 not found, @ref RK_ERROR (an unknown frame).
RK_API int rk_inverse_kinematics(void* p_handle,
                                 int p_owner,
                                 char const* p_frame,
                                 double const* p_target,
                                 int p_goal,
                                 double const* p_seed,
                                 double* p_out);

// ============================================================================
// A scenario played in this process
// ============================================================================

//! Opens a scenario with the library of its plugin package.
//! @param p_plugins Folder of the plugin packages (lib/robotik/plugins of
//!   the build), or NULL / empty for ROBOTIK_PLUGINS and the default.
//! @param p_view Makes the 3D view of the scenario, placed as the
//!   @c host.view section of its package asks, or NULL for none.
//! @return The scenario, or NULL (@ref rk_last_error).
RK_API rk_simulation* rk_simulation_open(char const* p_file,
                                         char const* p_plugins,
                                         rk_view_maker const* p_view);

//! Frees the scenario. NULL is allowed.
RK_API void rk_simulation_close(rk_simulation* p_sim);

//! Starts the scenario again.
//! @param p_seed The seed; negative keeps the seed of the scenario file.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_simulation_reset(rk_simulation* p_sim, long long p_seed);

//! Steps @p p_count times by @p p_dt seconds, or until the run ends.
//! @return 1 when the run ended, 0 when not, @ref RK_ERROR.
RK_API int rk_simulation_step(rk_simulation* p_sim, double p_dt, int p_count);

//! @return The clock of the scenario (s since the start), or NaN for a
//!   NULL handle (@ref rk_last_error). Cheaper than @ref rk_simulation_state, for a
//!   view that follows the run.
RK_API double rk_simulation_time(rk_simulation* p_sim);

//! Ends the run now and evaluates the final assertions.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_simulation_conclude(rk_simulation* p_sim);

//! @return The state of the run as JSON (scenario, time, seed, outcome,
//!   finished, passed, status of the controller, checks), or NULL.
RK_API char const* rk_simulation_state(rk_simulation* p_sim);

//! The value of a condition now ("(inside red_cube box)").
//! @return JSON (known, holds, value, expected, detail), or NULL when the
//!   condition does not compile.
RK_API char const* rk_simulation_evaluate(rk_simulation* p_sim,
                                          char const* p_condition);

//! Asks the planner of the scenario to reach goals, with the domain and the
//! facts of its @c planner: section.
//! @param p_goals PDDL literals, one per line, or one formula
//!   "(exists (?c - cup) (and (clean ?c) (on ?c table1)))": any object that
//!   fits.
//! @return @ref RK_OK, or @ref RK_ERROR when the scenario has no planner or
//!   a literal does not parse.
RK_API int rk_simulation_achieve(rk_simulation* p_sim, char const* p_goals);

//! Called by @ref rk_run after each step of the run.
//! @param p_time The clock of the scenario (s since the start).
//! @param p_scene The bodies of the run (@ref rk_scene_bodies), valid
//!   during the call only.
//! @param p_user The pointer given to @ref rk_run.
//! @return 0 to go on; another value stops the run there (the user closed
//!   the window): @ref rk_run then gives the verdicts at that time.
typedef int (*rk_stepped)(double p_time, rk_scene* p_scene, void* p_user);

//! Plays a scenario in this process from its start to its end, as
//! robotik-run does (the same step, timeout and safety net), then evaluates
//! its final assertions. The run is closed before the function returns.
//! @param p_seed The seed; negative keeps the seed of the scenario file.
//! @param p_inputs Values of inputs of the scenario, one @c name=value per
//!   line, or NULL / empty for their defaults.
//! @param p_llm Name of the language model of every dialog, or NULL /
//!   empty for the one of the scenario.
//! @param p_plugins As for @ref rk_simulation_open.
//! @param p_trace Not 0: print what the run did on the standard output
//!   (the story, each skill run, each plan), as robotik-run does.
//! @param p_view As for @ref rk_simulation_open.
//! @param p_stepped Called after each step (to draw a view), or NULL.
//! @param p_user Given to @p p_stepped.
//! @return The report of the run as JSON, the same as
//!   @c robotik-run @c --report, valid until the next call of rk_run in
//!   this thread; or NULL when the scenario does not load
//!   (@ref rk_last_error). A failed assertion is not an error: the report
//!   says it.
RK_API char const* rk_run(char const* p_file,
                          long long p_seed,
                          char const* p_inputs,
                          char const* p_llm,
                          char const* p_plugins,
                          int p_trace,
                          rk_view_maker const* p_view,
                          rk_stepped p_stepped,
                          void* p_user);

// ============================================================================
// Reinforcement learning: copies of a scenario stepped together
// ============================================================================

//! Opens @p p_count copies of a scenario as environments. The action of an
//! environment is the target of each joint of the robot; its observation
//! the positions and speeds of the joints, then the value of each observed
//! condition; its reward the weighted sum of the reward conditions, plus
//! @p p_success or @p p_failure when the scenario ends.
//! @param p_robot The robot driven, or NULL / empty for the only one.
//! @param p_threads Worker threads; 0: one per core.
//! @param p_observe Conditions observed, one per line, or NULL.
//! @param p_rewards Reward conditions, one per line, or NULL.
//! @param p_weights One weight per reward condition.
//! @param p_control Seconds between two actions.
//! @param p_physics Seconds of one physics step.
//! @param p_max_steps Actions per episode before a time limit; 0: none.
//! @param p_view Makes the 3D views of the environments shown, or NULL for
//!   none. The environments are built on the calling thread (the thread of
//!   the OpenGL context), then stepped by the workers; draw between two
//!   @ref rk_pool_step.
//! @param p_shown The environments shown, from 0: 1 for environment 0
//!   alone, the number of tiles of the view for a grid (@c rkv_window_open).
//!   0, or a NULL view: none. At most @p p_count.
//! @param p_eyes The scenes of the copies not shown, for a scenario whose
//!   cameras see (@c perception.fidelity: @c sensed; @c rkv_eyes), or NULL.
//!   The scenario chooses, not the view: a @c truth scenario draws no
//!   camera and its steps use no GPU; a @c sensed scenario needs a scene
//!   for every copy (a copy without one is a load error). The pool calls
//!   @p p_eyes only for a copy whose cameras wait for pictures: give it
//!   whenever a view exists, and a @c truth pool still uses no GPU. The
//!   copies shown
//!   get their scene from @p p_view, and @ref rk_pool_step draws the
//!   pictures after the step of the workers, on the calling thread. A
//!   picture then shows the world at the end of the action before, and its
//!   time says so (@ref rk_pool_camera_frame).
//! @return The pool, or NULL (@ref rk_last_error); NULL also when the
//!   controller of the scenario (behavior tree, planner, GRAFCET) runs a
//!   skill that reserves a joint of the robot that the actions command:
//!   the skill would refuse the actions during a step.
RK_API rk_pool* rk_pool_open(char const* p_file,
                             char const* p_plugins,
                             char const* p_robot,
                             int p_count,
                             int p_threads,
                             unsigned long long p_seed,
                             char const* p_observe,
                             char const* p_rewards,
                             double const* p_weights,
                             double p_success,
                             double p_failure,
                             double p_control,
                             double p_physics,
                             int p_max_steps,
                             rk_view_maker const* p_view,
                             int p_shown,
                             rk_view_maker const* p_eyes);

//! Frees the pool and joins its threads. NULL is allowed.
RK_API void rk_pool_close(rk_pool* p_pool);

//! @param p_out 3 values: count, observation size, action size.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_pool_sizes(rk_pool* p_pool, long long* p_out);

//! The buffers of the pool, valid until it is closed, one row per
//! environment: actions (written by the caller before @ref rk_pool_step),
//! observations and rewards (float32), dones and ends (uint8, ends hold the
//! C++ EpisodeEnd of an episode that ended at the last step, 0 otherwise).
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_pool_buffers(rk_pool* p_pool,
                           float** p_actions,
                           float const** p_observations,
                           float const** p_rewards,
                           uint8_t const** p_dones,
                           uint8_t const** p_ends);

//! What each environment saw at the end of its last finished episode, before
//! it started again (@ref rk_pool_buffers gives the observation after): the
//! observation to use for the value of an episode cut by the time.
//! @return A buffer as the observations, valid until the pool is closed, or
//!   NULL.
RK_API float const* rk_pool_final_observations(rk_pool* p_pool);

//! Starts every environment again with its own seed.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_pool_reset(rk_pool* p_pool);

//! Steps every environment with its row of actions; an environment whose
//! episode ended starts again.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_pool_step(rk_pool* p_pool);

//! @return The names of the joints of the environments, one per line, or
//!   NULL.
RK_API char const* rk_pool_joint_names(rk_pool* p_pool);

//! The lowest and highest position of each joint of the environments.
//! @param p_lower, p_upper One value per joint each.
//! @return @ref RK_OK or @ref RK_ERROR.
RK_API int rk_pool_joint_limits(rk_pool* p_pool,
                                double* p_lower,
                                double* p_upper);

// ============================================================================
// Sensors, of a robot opened alone or of the robot of a scenario
// ============================================================================

//! The sensors of the robot.
//! @return A JSON array, one object per sensor in the order of the robot
//!   file: @c name and @c type (@c "camera", @c "imu", @c "range",
//!   @c "force_torque", @c "microphone" or @c "sensor"); valid until the
//!   next call on the handle (for a robot opened alone: the next call of
//!   this function in this thread). NULL (@ref rk_last_error) for a NULL
//!   handle.
RK_API char const* rk_sensors(void* p_handle, int p_owner);

//! The colours of the last picture of a camera of the robot. A camera of a
//! simulation has a picture when its scenario asks for one
//! (@c perception.fidelity: @c sensed), drawn by the scene of a view
//! (@c rkv_maker, robotik_viewer_c.h), or when the plugin gives it a source
//! of its own (a real camera); a @c truth scenario draws none. The time of
//! the picture is the time of the world it shows.
//! @param p_name The name of the camera.
//! @param p_info 4 values written: width, height, channels (3 for RGB, 1
//!   for gray; 0 without a picture) and the time of the picture (s).
//! @param p_out Width x height x channels bytes, rows from the top, or NULL
//!   to read @p p_info only.
//! @param p_capacity The bytes of @p p_out; nothing is copied when it is
//!   too small.
//! @return 1 when the camera has a picture, 0 when it has none yet, or
//!   @ref RK_ERROR (an unknown name, a sensor that is not a camera).
RK_API int rk_camera_frame(void* p_handle,
                           int p_owner,
                           char const* p_name,
                           double* p_info,
                           uint8_t* p_out,
                           long long p_capacity);

//! @ref rk_camera_frame for the robot of copy @p p_copy of a pool. The
//! copies render their cameras when the pool was opened with eyes
//! (@ref rk_pool_open); the pictures are drawn after each
//! @ref rk_pool_step, so a camera shows the world at the end of the action
//! before. @c RK_ERROR also for a copy the pool does not have.
RK_API int rk_pool_camera_frame(rk_pool* p_pool,
                                int p_copy,
                                char const* p_name,
                                double* p_info,
                                uint8_t* p_out,
                                long long p_capacity);

// ============================================================================
// The scene: the bodies of an object and their poses, to draw them yourself
// ============================================================================

//! @return The scene of a robot opened alone, or NULL.
RK_API rk_scene* rk_robot_scene(rk_robot* p_robot);

//! @return The scene of a scenario, or NULL.
RK_API rk_scene* rk_simulation_scene(rk_simulation* p_sim);

//! @return The scene of the copy @p p_copy (0 to count - 1) of a pool, or
//!   NULL. Read it between two @ref rk_pool_step.
RK_API rk_scene* rk_pool_scene(rk_pool* p_pool, int p_copy);

//! Lists the bodies of the scene now, and keeps the list for
//! @ref rk_scene_poses. Call it again when a body appears or goes.
//! @return A JSON array, one object per body, valid until the next call on
//!   the scene; or NULL (@ref rk_last_error). Each object has:
//!   - @c name: the name of the body (a link of the URDF, an entity of the
//!     world file);
//!   - @c kind: @c "robot" (the root of a robot), @c "link" (a link of a
//!     robot or of its tool), @c "box", @c "container" (an open bin) or
//!     @c "actor" (a person, a model of the world file);
//!   - @c parent: the index in the array of the body it hangs from (a link
//!     from its parent link, the first link from its robot), or -1;
//!   - @c size (m, full extents along x, y, z) and @c color (RGB in [0, 1]):
//!     for @c "box" and @c "container" only.
//!   The scene of an object opened with a view also lists the meshes that
//!   the view hung on the links.
RK_API char const* rk_scene_bodies(rk_scene* p_scene);

//! The poses of the bodies listed by the last @ref rk_scene_bodies (lists
//! them first if it was never called), in the world of the simulation (z
//! up, as @c rk_frame_pose with @c p_world 1).
//! @param p_out 7 values per body (x, y, z, qw, qx, qy, qz); NaN for a body
//!   that went.
//! @param p_capacity The bodies @p p_out can hold; no more are written.
//! @return The number of bodies listed, or @ref RK_ERROR.
RK_API int rk_scene_poses(rk_scene* p_scene, double* p_out, int p_capacity);

#ifdef __cplusplus
}
#endif
