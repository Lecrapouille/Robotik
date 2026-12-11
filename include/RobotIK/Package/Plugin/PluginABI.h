// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PluginABI.h
//! Defines the C functions used between a plugin and the program that loads it.
//!
//! A plugin library contains related scenarios. The host chooses a scenario id
//! and passes it to @c setup. The interface uses C functions and data, with no
//! exceptions allowed across it. Two pointers carry C++ objects: @c simulation
//! provides a @c robotik::Simulation; @c bind_logic receives a @c
//! robotik::ScenarioLogic. These objects require matching RobotIK, compiler and
//! standard library builds. The host checks @c robotik_plugin_build_id before
//! any plugin calls and rejects a different build. See PluginBuildId.hpp.
//!
//! Every structure starts with its @c size: a newer host or plugin appends
//! fields at the end, and the other side checks the size before reading
//! them. Plugins do not use this file directly: @c PluginAPI.hpp wraps it.
//!
//! @code
//! // Host side, simplified:
//! void* lib = dlopen("librobotik_hello_world.so", RTLD_NOW);
//! auto abi = (uint32_t (*)(void))dlsym(lib, "robotik_plugin_abi_version");
//! if (abi() != ROBOTIK_PLUGIN_ABI_VERSION) { ... }
//! RobotIKPlugin* plugin = robotik_plugin_create(&host_api);
//! vtable.setup(plugin, "wave");
//! vtable.start(plugin);
//! @endcode
//!
//! @par Contract
//! - Promises: plain C functions and structures; every structure starts with
//!   its size.
//! - Expects: a plugin checks @c ROBOTIK_PLUGIN_ABI_VERSION before anything;
//!   the host loads only a plugin of its own build
//!   (@c robotik_plugin_build_id).
// ****************************************************************************

#ifndef ROBOTIK_PLUGIN_ABI_H
#define ROBOTIK_PLUGIN_ABI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

//! Version of this boundary; host and plugin must agree.
#define ROBOTIK_PLUGIN_ABI_VERSION 1U

//! Size of @ref RobotIKPluginInfo::id, final zero included.
#define ROBOTIK_PLUGIN_ID_CAP 64U
//! Size of @ref RobotIKPluginInfo::name.
#define ROBOTIK_PLUGIN_NAME_CAP 96U
//! Size of @ref RobotIKPluginInfo::version.
#define ROBOTIK_PLUGIN_VERSION_CAP 32U
//! Size of @ref RobotIKPluginInfo::category.
#define ROBOTIK_PLUGIN_CATEGORY_CAP 48U
//! Size of @ref RobotIKEvent::name.
#define ROBOTIK_PLUGIN_EVENT_NAME_CAP 96U

//! Log level: information.
#define ROBOTIK_LOG_INFO 0
//! Log level: something looks wrong.
#define ROBOTIK_LOG_WARNING 1
//! Log level: something failed.
#define ROBOTIK_LOG_ERROR 2

    //! A plugin instance. The host cannot read its contents.
    typedef struct RobotIKPlugin RobotIKPlugin;
    //! A host object. The plugin cannot read its contents.
    typedef struct RobotIKHost RobotIKHost;
    typedef struct RobotIKCanvas RobotIKCanvas;

    //! Result of every call across the boundary.
    typedef enum RobotIKPluginStatus
    {
        ROBOTIK_PLUGIN_OK = 0,        //!< Done.
        ROBOTIK_PLUGIN_ERR_ABI = 1,   //!< Host and plugin ABI versions differ.
        ROBOTIK_PLUGIN_ERR_STATE = 2, //!< Call not allowed in this state.
        ROBOTIK_PLUGIN_ERR_SETUP = 3, //!< The scenario could not be prepared.
        ROBOTIK_PLUGIN_ERR_RUNTIME = 4, //!< The plugin failed while running.
        ROBOTIK_PLUGIN_ERR_NOT_FOUND =
            5, //!< Unknown library, symbol or scenario.
    } RobotIKPluginStatus;

    //! What happened, in @ref RobotIKEvent::kind.
    typedef enum RobotIKEventKind
    {
        ROBOTIK_EVENT_NONE = 0,             //!< No event.
        ROBOTIK_EVENT_KEY_PRESSED = 1,      //!< A key; its code in @c code.
        ROBOTIK_EVENT_SCENARIO_STARTED = 2, //!< The run started.
        ROBOTIK_EVENT_SCENARIO_STOPPED = 3, //!< The run ended.
        ROBOTIK_EVENT_SKILL_COMPLETED =
            4, //!< A skill succeeded; its name in @c name.
        ROBOTIK_EVENT_SKILL_FAILED =
            5, //!< A skill failed; its name in @c name.
        ROBOTIK_EVENT_ASSERTION_CHANGED =
            6, //!< An assertion changed; @c name and @c flag.
    } RobotIKEventKind;

    //! Key codes of @c RobotIKCanvas::key_down and of key events: the
    //! letters and digits are their upper-case ASCII code ('W', '1'); the
    //! other keys below.
    enum
    {
        ROBOTIK_KEY_UP = 256,    //!< Up arrow.
        ROBOTIK_KEY_DOWN = 257,  //!< Down arrow.
        ROBOTIK_KEY_LEFT = 258,  //!< Left arrow.
        ROBOTIK_KEY_RIGHT = 259, //!< Right arrow.
        ROBOTIK_KEY_SPACE = 32,  //!< Space bar.
    };

    //! Who the plugin is, filled by @ref robotik_plugin_query.
    typedef struct RobotIKPluginInfo
    {
        uint32_t size;                  //!< sizeof, set by the host.
        uint32_t abi_version;           //!< ABI version, set by the host.
        char id[ROBOTIK_PLUGIN_ID_CAP]; //!< Plugin id, as in @c plugin.yaml.
        char name[ROBOTIK_PLUGIN_NAME_CAP];         //!< Name shown to the user.
        char version[ROBOTIK_PLUGIN_VERSION_CAP];   //!< Plugin version text.
        char category[ROBOTIK_PLUGIN_CATEGORY_CAP]; //!< Group in the plugin
                                                    //!< list.
    } RobotIKPluginInfo;

    //! One event sent by the host to the plugin (see @c subscribe).
    typedef struct RobotIKEvent
    {
        uint32_t size; //!< sizeof the structure.
        uint32_t kind; //!< A @ref RobotIKEventKind.
        int32_t code;  //!< Key code of a key event.
        double number; //!< Spare value; 0 for the current events.
        char name[ROBOTIK_PLUGIN_EVENT_NAME_CAP]; //!< Skill or assertion name.
        //! Assertion result, 1 when the check passes.
        int32_t flag;
    } RobotIKEvent;

    //! Small widget toolkit the host gives to a panel draw function. The plugin
    //! draws without linking to a UI library.
    typedef struct RobotIKCanvas
    {
        uint32_t size; //!< sizeof the structure, to check the appended fields.
        void* impl;    //!< Host data; do not touch.
        //! Writes one line of text.
        void (*text)(RobotIKCanvas const* canvas, char const* line);
        //! Writes one line of text in a color (each channel in [0, 1]).
        void (*text_colored)(RobotIKCanvas const* canvas,
                             float red,
                             float green,
                             float blue,
                             char const* line);
        //! Draws a button; returns 1 when clicked.
        int (*button)(RobotIKCanvas const* canvas, char const* label);
        //! Draws a check box bound to @c *value; returns 1 when changed.
        int (*checkbox)(RobotIKCanvas const* canvas,
                        char const* label,
                        int* value);
        //! Draws a slider bound to @c *value; returns 1 when changed.
        int (*slider_int)(RobotIKCanvas const* canvas,
                          char const* label,
                          int* value,
                          int min_value,
                          int max_value);
        //! Draws a horizontal line.
        void (*separator)(RobotIKCanvas const* canvas);
        /* Appended: check size before use. Returns 1 when clicked. */
        int (*radio)(RobotIKCanvas const* canvas,
                     char const* label,
                     int active);
        /* Appended: check size before use. Returns 1 while the key is held
           and the panel has the keyboard focus (no text field editing):
           keys never reach a panel the user is not looking at. */
        int (*key_down)(RobotIKCanvas const* canvas, int32_t key);
        /* Appended: check size before use. Draws @c count values as a line,
           oldest first, between @c min_value and @c max_value. */
        void (*plot_lines)(RobotIKCanvas const* canvas,
                           char const* label,
                           float const* values,
                           int32_t count,
                           float min_value,
                           float max_value);
        /* Appended: check size before use. Puts the next widget on the
           same line as the last one (buttons in a row, a grid). */
        void (*same_line)(RobotIKCanvas const* canvas);
    } RobotIKCanvas;

    //! Life cycle functions of a plugin, filled by @ref robotik_plugin_query.
    typedef struct RobotIKPluginVTable
    {
        uint32_t size;        //!< sizeof, set by the host.
        uint32_t abi_version; //!< ABI version, set by the host.
        //! Prepares the scenario @c scenario_id (an id of @c plugin.yaml).
        RobotIKPluginStatus (*setup)(RobotIKPlugin* plugin,
                                     char const* scenario_id);
        //! Starts the prepared scenario.
        RobotIKPluginStatus (*start)(RobotIKPlugin* plugin);
        //! Advances by @c dt seconds.
        RobotIKPluginStatus (*update)(RobotIKPlugin* plugin, double dt);
        //! Receives an event the plugin subscribed to.
        RobotIKPluginStatus (*on_event)(RobotIKPlugin* plugin,
                                        RobotIKEvent const* event);
        //! Pauses (1) or resumes (0).
        RobotIKPluginStatus (*pause)(RobotIKPlugin* plugin, int paused);
        //! Ends the run.
        RobotIKPluginStatus (*stop)(RobotIKPlugin* plugin);
        //! Releases the resources before destruction.
        RobotIKPluginStatus (*shutdown)(RobotIKPlugin* plugin);
    } RobotIKPluginVTable;

    //! Writes a message in the host log (@c ROBOTIK_LOG_* level).
    typedef void (*RobotIKLogFn)(RobotIKHost* host,
                                 int level,
                                 char const* message);
    //! Reports an error to the host (shown to the user).
    typedef void (*RobotIKErrorFn)(RobotIKHost* host, char const* message);
    //! Asks for the events of a @ref RobotIKEventKind; returns 1 on success.
    typedef int (*RobotIKSubscribeFn)(RobotIKHost* host, uint32_t kind);
    //! Adds a menu entry calling @c callback(user); returns its handle.
    typedef uint32_t (*RobotIKAddMenuFn)(RobotIKHost* host,
                                         char const* menu,
                                         char const* item,
                                         void (*callback)(void* user),
                                         void* user);
    //! Adds a panel drawn by @c draw(user, canvas) every frame; returns its
    //! handle.
    typedef uint32_t (*RobotIKAddPanelFn)(
        RobotIKHost* host,
        char const* id,
        char const* title,
        void (*draw)(void* user, RobotIKCanvas const* canvas),
        void* user);
    //! Removes a menu entry or a panel by its handle.
    typedef void (*RobotIKRemoveUiFn)(RobotIKHost* host, uint32_t handle);
    //! Path of the scenario file being run.
    typedef char const* (*RobotIKScenarioPathFn)(RobotIKHost* host);
    //! Pointer to the run @c robotik::Simulation, or null. The C interface does
    //! not expose its contents.
    typedef void* (*RobotIKSimulationFn)(RobotIKHost* host);
    //! Gives the host the @c robotik::ScenarioLogic of the plugin.
    typedef void (*RobotIKBindLogicFn)(RobotIKHost* host, void* logic);

    //! Services of the host, given to @ref robotik_plugin_create.
    typedef struct RobotIKHostAPI
    {
        uint32_t size;                  //!< sizeof the structure.
        uint32_t abi_version;           //!< ABI version of the host.
        RobotIKHost* host;              //!< First argument of every function.
        RobotIKLogFn log;               //!< Writes in the log.
        RobotIKErrorFn report_error;    //!< Reports an error.
        RobotIKSubscribeFn subscribe;   //!< Asks for events.
        RobotIKAddMenuFn add_menu_item; //!< Adds a menu entry.
        RobotIKAddPanelFn add_panel;    //!< Adds a panel.
        RobotIKRemoveUiFn remove_ui;    //!< Removes an entry or a panel.
        RobotIKScenarioPathFn scenario_path; //!< Gives the scenario file.
        RobotIKSimulationFn simulation;      //!< Gives the simulation.
        RobotIKBindLogicFn bind_logic;       //!< Binds the scenario logic.
    } RobotIKHostAPI;

    //! ABI version implemented by the library. Compared before @c query.
    //! @return @ref ROBOTIK_PLUGIN_ABI_VERSION of the library build.
    uint32_t robotik_plugin_abi_version(void);

    //! Build of RobotIK the library was compiled with: the text of
    //! @c ROBOTIK_PLUGIN_BUILD_ID (PluginBuildId.hpp). Compared before
    //! @c query, because @c simulation and @c bind_logic carry C++ objects.
    //! @return A text owned by the library.
    char const* robotik_plugin_build_id(void);

    //! Describes the plugin. Both structures arrive with their size and
    //! abi_version set by the host.
    //! @param info Receives the id, name, version and category.
    //! @param api Receives the life cycle functions.
    //! @return False when the plugin cannot fill them (ABI mismatch).
    bool robotik_plugin_query(RobotIKPluginInfo* info,
                              RobotIKPluginVTable* api);

    //! Creates one instance.
    //! @param host Services of the host; the host pointer inside must outlive
    //!   the instance.
    //! @return The instance, or null on failure.
    RobotIKPlugin* robotik_plugin_create(RobotIKHostAPI const* host);

    //! Destroys an instance created by @ref robotik_plugin_create.
    //! @param plugin Instance to destroy.
    void robotik_plugin_destroy(RobotIKPlugin* plugin);

#ifdef __cplusplus
}
#endif

#endif
