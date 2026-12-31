// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PluginExport.hpp
//! The border of a plugin: makes the C functions that the host loads from the
//! C++ class of the plugin (@ref ROBOTIK_EXPORT_PLUGIN). A plugin includes
//! PluginAPI.hpp, which gives this file.
//!
//! @par Contract
//! - Promises: a C++ exception stops here and becomes an error status.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Package/Plugin/BuiltinPlugins.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginAPI.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginBuildId.hpp"

#include <cstdint>
#include <cstring>
#include <exception>
#include <new>
#include <string>
#include <string_view>

namespace robotik
{

namespace plugin_detail
{

// ----------------------------------------------------------------------------
//! What the host sees as a @c RobotIKPlugin: a copy of the host API, the
//! functions of the menus and panels, and the C++ plugin object.
//! @tparam T Plugin class.
// ----------------------------------------------------------------------------
template <class T>
struct Box
{
    RobotIKHostAPI api{};      //!< Copy of the services of the host.
    HostCallbacks callbacks{}; //!< Menu and panel functions.
    T object;                  //!< The plugin.
};

//! @return The plugin storage referred to by this pointer.
template <class T>
Box<T>* boxOf(RobotIKPlugin* p_plugin)
{
    return reinterpret_cast<Box<T>*>(p_plugin);
}

//! Reports @p_message to the host, if it can receive it.
inline void report(RobotIKHostAPI const* p_api, char const* p_message)
{
    if (p_api != nullptr && p_api->report_error != nullptr &&
        p_api->host != nullptr && p_message != nullptr)
    {
        p_api->report_error(p_api->host, p_message);
    }
}

// ----------------------------------------------------------------------------
//! Runs one step of the plugin: an exception becomes @p p_failure and a
//! message to the user; nothing C++ crosses the border.
//! @param p_plugin Opaque instance.
//! @param p_failure Status of a step that throws.
//! @param p_what Name of the step, for an exception without message.
//! @param p_step Calls the step with the object and its host view.
// ----------------------------------------------------------------------------
template <class T, class Step>
RobotIKPluginStatus guard(RobotIKPlugin* p_plugin,
                          RobotIKPluginStatus p_failure,
                          char const* p_what,
                          Step&& p_step)
{
    Box<T>* self = boxOf<T>(p_plugin);
    if (self == nullptr)
    {
        return ROBOTIK_PLUGIN_ERR_RUNTIME;
    }
    try
    {
        Host host(&self->api, &self->callbacks);
        p_step(self->object, host);
        return ROBOTIK_PLUGIN_OK;
    }
    catch (std::exception const& error)
    {
        report(&self->api, error.what());
    }
    catch (...)
    {
        report(&self->api,
               (std::string("plugin ") + p_what + " failed").c_str());
    }
    return p_failure;
}

// ----------------------------------------------------------------------------
//! Copies a string into a fixed C buffer, final zero included.
//! @return False when the text does not fit.
// ----------------------------------------------------------------------------
inline bool
copyField(char* p_dest, std::size_t p_capacity, std::string_view p_value)
{
    if (p_dest == nullptr || p_value.size() + 1U > p_capacity)
    {
        return false;
    }
    if (!p_value.empty())
    {
        std::memcpy(p_dest, p_value.data(), p_value.size());
    }
    p_dest[p_value.size()] = '\0';
    return true;
}

//! C entry of a step without argument.
template <class T, void (Plugin::*METHOD)(Host&)>
RobotIKPluginStatus call(RobotIKPlugin* p_plugin)
{
    return guard<T>(p_plugin,
                    ROBOTIK_PLUGIN_ERR_RUNTIME,
                    "step",
                    [](T& p_object, Host& p_host)
                    { (static_cast<Plugin&>(p_object).*METHOD)(p_host); });
}

//! C entries of the steps of @p T that have an argument.
template <class T>
struct Thunks
{
    static RobotIKPluginStatus setup(RobotIKPlugin* p_plugin,
                                     char const* p_scenario)
    {
        std::string_view const scenario =
            p_scenario != nullptr ? p_scenario : "";
        return guard<T>(p_plugin,
                        ROBOTIK_PLUGIN_ERR_SETUP,
                        "setup",
                        [&](T& p_object, Host& p_host)
                        { p_object.setup(p_host, scenario); });
    }
    static RobotIKPluginStatus update(RobotIKPlugin* p_plugin, double p_dt)
    {
        return guard<T>(p_plugin,
                        ROBOTIK_PLUGIN_ERR_RUNTIME,
                        "update",
                        [=](T& p_object, Host& p_host)
                        { p_object.update(p_host, Seconds(p_dt)); });
    }
    static RobotIKPluginStatus event(RobotIKPlugin* p_plugin,
                                     RobotIKEvent const* p_event)
    {
        if (p_event == nullptr)
        {
            return ROBOTIK_PLUGIN_ERR_RUNTIME;
        }
        return guard<T>(p_plugin,
                        ROBOTIK_PLUGIN_ERR_RUNTIME,
                        "event",
                        [=](T& p_object, Host& p_host)
                        { p_object.onEvent(p_host, *p_event); });
    }
    static RobotIKPluginStatus pause(RobotIKPlugin* p_plugin, int p_paused)
    {
        return guard<T>(p_plugin,
                        ROBOTIK_PLUGIN_ERR_RUNTIME,
                        "pause",
                        [=](T& p_object, Host& p_host)
                        { p_object.pause(p_host, p_paused != 0); });
    }
};

//! Stores a C++ function pointer in a C function pointer of the same size.
template <class CFunction, class CppFunction>
void assignFunction(CFunction* p_dest, CppFunction p_function)
{
    static_assert(sizeof(CFunction) == sizeof(CppFunction));
    std::memcpy(p_dest, &p_function, sizeof(p_function));
}

//! Fills the vtable with the thunks of @p T.
template <class T>
void fillTable(RobotIKPluginVTable* p_api)
{
    p_api->size = static_cast<std::uint32_t>(sizeof(RobotIKPluginVTable));
    p_api->abi_version = ROBOTIK_PLUGIN_ABI_VERSION;
    assignFunction(&p_api->setup, &Thunks<T>::setup);
    assignFunction(&p_api->start, &call<T, &Plugin::start>);
    assignFunction(&p_api->update, &Thunks<T>::update);
    assignFunction(&p_api->on_event, &Thunks<T>::event);
    assignFunction(&p_api->pause, &Thunks<T>::pause);
    assignFunction(&p_api->stop, &call<T, &Plugin::stop>);
    assignFunction(&p_api->shutdown, &call<T, &Plugin::shutdown>);
}

// ----------------------------------------------------------------------------
//! Implement @c robotik_plugin_query. Check structure sizes and interface
//! versions, then copy @c T::describe() and the function table.
//! @return False on a mismatch or a field too long.
// ----------------------------------------------------------------------------
template <class T>
bool queryPlugin(RobotIKPluginInfo* p_info, RobotIKPluginVTable* p_api)
{
    if (p_info == nullptr || p_api == nullptr)
    {
        return false;
    }
    if (p_info->size < sizeof(RobotIKPluginInfo) ||
        p_api->size < sizeof(RobotIKPluginVTable))
    {
        return false;
    }
    if (p_info->abi_version != ROBOTIK_PLUGIN_ABI_VERSION ||
        p_api->abi_version != ROBOTIK_PLUGIN_ABI_VERSION)
    {
        return false;
    }
    try
    {
        PluginInfo const described = T::describe();
        if (!copyField(p_info->id, sizeof(p_info->id), described.id) ||
            !copyField(p_info->name, sizeof(p_info->name), described.name) ||
            !copyField(
                p_info->version, sizeof(p_info->version), described.version) ||
            !copyField(
                p_info->category, sizeof(p_info->category), described.category))
        {
            return false;
        }
        fillTable<T>(p_api);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

// ----------------------------------------------------------------------------
//! Body of @c robotik_plugin_create: checks the host API, then builds a
//! @ref Box holding a default-constructed @p T.
//! @return The instance, or null.
// ----------------------------------------------------------------------------
template <class T>
RobotIKPlugin* createPlugin(RobotIKHostAPI const* p_host)
{
    if (p_host == nullptr || p_host->size < sizeof(RobotIKHostAPI) ||
        p_host->abi_version != ROBOTIK_PLUGIN_ABI_VERSION ||
        p_host->host == nullptr)
    {
        return nullptr;
    }
    try
    {
        auto* plugin = new Box<T>();
        plugin->api = *p_host;
        return reinterpret_cast<RobotIKPlugin*>(plugin);
    }
    catch (...)
    {
        report(p_host, "plugin create failed");
        return nullptr;
    }
}

//! Body of @c robotik_plugin_destroy.
template <class T>
void destroyPlugin(RobotIKPlugin* p_plugin)
{
    delete boxOf<T>(p_plugin);
}

//! Body of @c robotik_plugin_abi_version.
inline std::uint32_t abiVersion()
{
    return ROBOTIK_PLUGIN_ABI_VERSION;
}

//! Body of @c robotik_plugin_build_id.
inline char const* buildId()
{
    return ROBOTIK_PLUGIN_BUILD_ID;
}

//! The five functions of a plugin linked into the program.
//! @param p_library The name of the library that it would be.
template <class T>
BuiltinPlugin builtin(char const* p_library)
{
    auto const erase = [](auto p_function)
    { return reinterpret_cast<BuiltinFunction>(p_function); };
    return { p_library,
             { { { "robotik_plugin_abi_version", erase(&abiVersion) },
                 { "robotik_plugin_build_id", erase(&buildId) },
                 { "robotik_plugin_query", erase(&queryPlugin<T>) },
                 { "robotik_plugin_create", erase(&createPlugin<T>) },
                 { "robotik_plugin_destroy", erase(&destroyPlugin<T>) } } } };
}

} // namespace plugin_detail

} // namespace robotik

// ****************************************************************************
//! Export the plugin C functions for @p Type. Use this macro in one source
//! file.
//!
//! @p Type is default-constructible and provides @c static PluginInfo
//! describe().
//!
//! @code
//! class MyPlugin final : public robotik::Plugin
//! {
//! public:
//!     static robotik::PluginInfo describe() { return { .id =
//!     "robotik.my_plugin" }; }
//! };
//! ROBOTIK_EXPORT_PLUGIN(MyPlugin)
//! @endcode
// ****************************************************************************
#if defined(ROBOTIK_PLUGIN_LIBRARY)
// A web build links the plugins into the page. demos/plugin.mk sets
// ROBOTIK_PLUGIN_LIBRARY="librobotik_x.so": each plugin adds its five functions
// to the table of BuiltinPlugins.hpp, under the name of its library.
#    define ROBOTIK_EXPORT_PLUGIN(Type)                                \
        [[maybe_unused]] static bool const ROBOTIK_PLUGIN_REGISTERED = \
            robotik::registerBuiltinPlugin(                            \
                robotik::plugin_detail::builtin<Type>(                 \
                    ROBOTIK_PLUGIN_LIBRARY));
#else
#    define ROBOTIK_EXPORT_PLUGIN(Type)                                      \
        extern "C"                                                           \
        {                                                                    \
            uint32_t robotik_plugin_abi_version(void)                        \
            {                                                                \
                return robotik::plugin_detail::abiVersion();                 \
            }                                                                \
            char const* robotik_plugin_build_id(void)                        \
            {                                                                \
                return robotik::plugin_detail::buildId();                    \
            }                                                                \
            bool robotik_plugin_query(RobotIKPluginInfo* info,               \
                                      RobotIKPluginVTable* api)              \
            {                                                                \
                return robotik::plugin_detail::queryPlugin<Type>(info, api); \
            }                                                                \
            RobotIKPlugin* robotik_plugin_create(RobotIKHostAPI const* host) \
            {                                                                \
                return robotik::plugin_detail::createPlugin<Type>(host);     \
            }                                                                \
            void robotik_plugin_destroy(RobotIKPlugin* plugin)               \
            {                                                                \
                robotik::plugin_detail::destroyPlugin<Type>(plugin);         \
            }                                                                \
        }
#endif
