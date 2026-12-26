// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Simulation/Package/Plugin/PluginManager.hpp"
#include "RobotIK/Simulation/Package/Plugin/BuiltinPlugins.hpp"
#include "RobotIK/Simulation/Package/Plugin/PluginBuildId.hpp"

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <utility>

#if defined(_WIN32)
#    define WIN32_LEAN_AND_MEAN
#    include <windows.h>
#else
#    include <dlfcn.h>
#endif

namespace robotik
{

#if defined(_WIN32)

// -----------------------------------------------------------------------------
//! Opens a library.
//! @return Null when it does not open; @p p_error then says why.
static void* openLibrary(std::string const& p_path, std::string& p_error)
{
    HMODULE const library =
        LoadLibraryW(std::filesystem::path(p_path).c_str());
    if (library == nullptr)
    {
        p_error = "cannot load " + p_path + " (Windows error " +
                  std::to_string(GetLastError()) + ")";
    }
    return library;
}

// -----------------------------------------------------------------------------
static void* findSymbol(void* p_library,
                        char const* p_name,
                        std::string& p_error)
{
    FARPROC const address =
        GetProcAddress(static_cast<HMODULE>(p_library), p_name);
    if (address == nullptr)
    {
        p_error = std::string("missing symbol ") + p_name;
    }
    void* result = nullptr;
    static_assert(sizeof(result) == sizeof(address));
    std::memcpy(&result, &address, sizeof(result));
    return result;
}

// -----------------------------------------------------------------------------
static void closeLibrary(void* /*p_library*/)
{
    // The code stays mapped, as with RTLD_NODELETE elsewhere: the threads of
    // a dependency may outlive the plugin.
}

#else

// -----------------------------------------------------------------------------
//! Opens a library.
//! @return Null when it does not open; @p p_error then says why.
static void* openLibrary([[maybe_unused]] std::string const& p_path,
                         std::string& p_error)
{
    // NODELETE: dlclose must not unmap the code. A plugin's dependencies
    // (OpenCV and its thread pool) keep threads alive after the plugin is
    // gone; unmapping them crashes the host at the next library switch.
    void* const library =
        dlopen(p_path.c_str(), RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
    if (library == nullptr)
    {
        char const* const failure = dlerror();
        p_error = failure != nullptr ? failure : "dlopen failed";
    }
    return library;
}

// -----------------------------------------------------------------------------
static void* findSymbol(void* p_library,
                        char const* p_name,
                        std::string& p_error)
{
    dlerror();
    void* const address = dlsym(p_library, p_name);
    char const* const failure = dlerror();
    if (failure != nullptr || address == nullptr)
    {
        p_error = failure != nullptr ? failure
                                     : std::string("missing symbol ") + p_name;
        return nullptr;
    }
    return address;
}

// -----------------------------------------------------------------------------
static void closeLibrary(void* p_library)
{
    dlclose(p_library);
}

#endif

// -----------------------------------------------------------------------------
//! Loads one function pointer from the plugin: from the table of the
//! plugins compiled in the program, else from the opened library.
template <class Function>
static Function symbol(BuiltinPlugin const* p_builtin,
                       void* p_library,
                       char const* p_name,
                       std::string& p_error)
{
    if (p_builtin != nullptr)
    {
        BuiltinFunction const function = builtinSymbol(*p_builtin, p_name);
        if (function == nullptr)
        {
            p_error = std::string("missing symbol ") + p_name;
            return nullptr;
        }
        return reinterpret_cast<Function>(function);
    }
    void* const address = findSymbol(p_library, p_name, p_error);
    if (address == nullptr)
    {
        return nullptr;
    }
    Function function = nullptr;
    static_assert(sizeof(Function) == sizeof(address));
    std::memcpy(&function, &address, sizeof(function));
    return function;
}

// -----------------------------------------------------------------------------
PluginManager::~PluginManager()
{
    unload();
}

// -----------------------------------------------------------------------------
void PluginManager::clearSymbols()
{
    m_api = {};
    m_create = nullptr;
    m_destroy = nullptr;
    m_instance = nullptr;
    m_id.clear();
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::fail(RobotIKPluginStatus p_status,
                                        std::string p_message)
{
    m_error = std::move(p_message);
    return p_status;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::load(std::string const& p_path)
{
    if (m_state != PluginState::Unloaded)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin is already loaded");
    }
    m_error.clear();
    std::string const file = std::filesystem::path(p_path).filename().string();
    m_builtin = findBuiltinPlugin(file);
    if (m_builtin == nullptr)
    {
#if defined(__EMSCRIPTEN__)
        // The page cannot open a library: only the compiled-in plugins run.
        return fail(ROBOTIK_PLUGIN_ERR_NOT_FOUND,
                    "plugin " + file + " is not in the web build");
#else
        std::string error;
        m_library = openLibrary(p_path, error);
        if (m_library == nullptr)
        {
            return fail(ROBOTIK_PLUGIN_ERR_NOT_FOUND, std::move(error));
        }
#endif
    }

    using AbiFn = std::uint32_t (*)();
    using BuildIdFn = char const* (*)();
    using QueryFn = bool (*)(RobotIKPluginInfo*, RobotIKPluginVTable*);
    using CreateFn = RobotIKPlugin* (*)(RobotIKHostAPI const*);
    using DestroyFn = void (*)(RobotIKPlugin*);

    auto missing = [this](std::string p_message)
    {
        unload();
        return fail(ROBOTIK_PLUGIN_ERR_NOT_FOUND, std::move(p_message));
    };
    AbiFn const abi = symbol<AbiFn>(
        m_builtin, m_library, "robotik_plugin_abi_version", m_error);
    if (abi == nullptr)
    {
        return missing(m_error);
    }
    if (abi() != ROBOTIK_PLUGIN_ABI_VERSION)
    {
        unload();
        return fail(ROBOTIK_PLUGIN_ERR_ABI,
                    "plugin ABI version is not compatible");
    }
    // The C table carries C++ objects: only a plugin of this build reads them
    // as this host does.
    BuildIdFn const build = symbol<BuildIdFn>(
        m_builtin, m_library, "robotik_plugin_build_id", m_error);
    if (build == nullptr)
    {
        unload();
        return fail(ROBOTIK_PLUGIN_ERR_ABI,
                    "plugin built with an older RobotIK SDK (no "
                    "robotik_plugin_build_id): build it again");
    }
    if (std::strcmp(build(), ROBOTIK_PLUGIN_BUILD_ID) != 0)
    {
        std::string const plugin = build();
        unload();
        return fail(ROBOTIK_PLUGIN_ERR_ABI,
                    "plugin built with another RobotIK build: '" + plugin +
                        "', this host is '" ROBOTIK_PLUGIN_BUILD_ID "'");
    }
    QueryFn const query =
        symbol<QueryFn>(m_builtin, m_library, "robotik_plugin_query", m_error);
    if (query == nullptr)
    {
        return missing(m_error);
    }
    m_create = symbol<CreateFn>(
        m_builtin, m_library, "robotik_plugin_create", m_error);
    if (m_create == nullptr)
    {
        return missing(m_error);
    }
    m_destroy = symbol<DestroyFn>(
        m_builtin, m_library, "robotik_plugin_destroy", m_error);
    if (m_destroy == nullptr)
    {
        return missing(m_error);
    }

    RobotIKPluginInfo info{};
    info.size = static_cast<std::uint32_t>(sizeof(info));
    info.abi_version = ROBOTIK_PLUGIN_ABI_VERSION;
    m_api = {};
    m_api.size = static_cast<std::uint32_t>(sizeof(m_api));
    m_api.abi_version = ROBOTIK_PLUGIN_ABI_VERSION;
    if (!query(&info, &m_api) || m_api.setup == nullptr ||
        m_api.start == nullptr || m_api.update == nullptr ||
        m_api.stop == nullptr || m_api.shutdown == nullptr)
    {
        unload();
        return fail(ROBOTIK_PLUGIN_ERR_ABI, "plugin query failed");
    }
    m_id = info.id;
    m_state = PluginState::Loaded;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::create(RobotIKHostAPI const* p_host)
{
    if (m_state != PluginState::Loaded || m_create == nullptr)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin is not loaded");
    }
    m_instance = m_create(p_host);
    if (m_instance == nullptr)
    {
        return fail(ROBOTIK_PLUGIN_ERR_RUNTIME, "plugin create failed");
    }
    m_state = PluginState::Created;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::setup(std::string const& p_scenario_id)
{
    if ((m_state != PluginState::Created && m_state != PluginState::Stopped &&
         m_state != PluginState::Shutdown) ||
        m_instance == nullptr || m_api.setup == nullptr)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin cannot be prepared");
    }
    RobotIKPluginStatus const status =
        m_api.setup(m_instance, p_scenario_id.c_str());
    if (status != ROBOTIK_PLUGIN_OK)
    {
        return status;
    }
    m_state = PluginState::Setup;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::start()
{
    if ((m_state != PluginState::Setup && m_state != PluginState::Stopped) ||
        m_instance == nullptr)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin cannot start");
    }
    RobotIKPluginStatus const status = m_api.start(m_instance);
    if (status != ROBOTIK_PLUGIN_OK)
    {
        return status;
    }
    m_state = PluginState::Running;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::update(double p_dt)
{
    if (m_state != PluginState::Running || m_instance == nullptr)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin is not running");
    }
    RobotIKPluginStatus const status = m_api.update(m_instance, p_dt);
    if (status != ROBOTIK_PLUGIN_OK)
    {
        return status;
    }
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::onEvent(RobotIKEvent const& p_event)
{
    if (m_instance == nullptr ||
        (m_state != PluginState::Setup && m_state != PluginState::Running &&
         m_state != PluginState::Paused))
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin cannot receive events");
    }
    if (m_api.on_event == nullptr)
    {
        return ROBOTIK_PLUGIN_OK;
    }
    return m_api.on_event(m_instance, &p_event);
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::pause(bool p_paused)
{
    if (p_paused)
    {
        if (m_state != PluginState::Running)
        {
            return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin is not running");
        }
    }
    else if (m_state != PluginState::Paused)
    {
        return fail(ROBOTIK_PLUGIN_ERR_STATE, "plugin is not paused");
    }
    if (m_api.pause != nullptr && m_instance != nullptr)
    {
        RobotIKPluginStatus const status =
            m_api.pause(m_instance, p_paused ? 1 : 0);
        if (status != ROBOTIK_PLUGIN_OK)
        {
            return status;
        }
    }
    m_state = p_paused ? PluginState::Paused : PluginState::Running;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::stop()
{
    if (m_state != PluginState::Running && m_state != PluginState::Paused)
    {
        return ROBOTIK_PLUGIN_OK;
    }
    RobotIKPluginStatus const status =
        m_instance != nullptr ? m_api.stop(m_instance) : ROBOTIK_PLUGIN_OK;
    m_state = PluginState::Stopped;
    if (status != ROBOTIK_PLUGIN_OK)
    {
        return status;
    }
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::shutdown()
{
    if (m_state == PluginState::Unloaded || m_state == PluginState::Loaded ||
        m_state == PluginState::Shutdown || m_instance == nullptr)
    {
        return ROBOTIK_PLUGIN_OK;
    }
    if (m_state == PluginState::Running || m_state == PluginState::Paused)
    {
        stop();
    }
    RobotIKPluginStatus const status = m_api.shutdown(m_instance);
    m_state = PluginState::Shutdown;
    if (status != ROBOTIK_PLUGIN_OK)
    {
        return status;
    }
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::destroy()
{
    if (m_instance == nullptr)
    {
        if (m_state == PluginState::Created ||
            m_state == PluginState::Shutdown ||
            m_state == PluginState::Stopped || m_state == PluginState::Setup)
        {
            m_state = PluginState::Loaded;
        }
        return ROBOTIK_PLUGIN_OK;
    }
    if (m_state == PluginState::Running || m_state == PluginState::Paused)
    {
        stop();
    }
    if (m_state != PluginState::Shutdown && m_state != PluginState::Created &&
        m_state != PluginState::Stopped && m_state != PluginState::Setup)
    {
        shutdown();
    }
    if (m_destroy != nullptr)
    {
        m_destroy(m_instance);
    }
    m_instance = nullptr;
    m_state = m_library != nullptr || m_builtin != nullptr
                  ? PluginState::Loaded
                  : PluginState::Unloaded;
    m_error.clear();
    return ROBOTIK_PLUGIN_OK;
}

// -----------------------------------------------------------------------------
RobotIKPluginStatus PluginManager::unload()
{
    if (m_instance != nullptr)
    {
        destroy();
    }
    clearSymbols();
    if (m_library != nullptr)
    {
        closeLibrary(m_library);
        m_library = nullptr;
    }
    m_builtin = nullptr;
    m_state = PluginState::Unloaded;
    return ROBOTIK_PLUGIN_OK;
}

} // namespace robotik
