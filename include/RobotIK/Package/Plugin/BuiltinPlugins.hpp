// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file BuiltinPlugins.hpp
//! Lists plugins built into the program, for platforms that cannot load a
//! separate library file.
//!
//! Web builds cannot load separate plugin libraries. They include plugin code
//! in the page itself. Each plugin adds its five C functions to this table at
//! startup. @ref ROBOTIK_EXPORT_PLUGIN handles this when @c
//! ROBOTIK_PLUGIN_LIBRARY is defined; see @c demos/plugin.mk. The table key is
//! the library name from @c library.entrypoint in @c plugin.yaml. @ref
//! PluginManager::load checks the table before trying @c dlopen.
//!
//! @par Contract
//! - Promises: @ref findBuiltinPlugin gives the plugin registered under this
//!   file name, or null. The table is built before @c main and never
//!   changes after.
//! - Expects: one registration per library name; a second one is refused
//!   (@ref registerBuiltinPlugin returns false).
// ****************************************************************************

#pragma once

#include <array>
#include <string_view>

namespace robotik
{

//! Stores a plugin function address without its original type. @ref
//! PluginManager knows the type for each function name and restores it before
//! use.
using BuiltinFunction = void (*)();

// ****************************************************************************
//! The exported name and address of one plugin C function.
// ****************************************************************************
struct BuiltinSymbol
{
    char const* name = nullptr;         //!< As @c dlsym would ask it.
    BuiltinFunction function = nullptr; //!< Address, cast to its type.
};

// ****************************************************************************
//! A plugin compiled into the program.
//!
//! @code
//! // What ROBOTIK_EXPORT_PLUGIN(HelloWorldPlugin) makes in the web build:
//! robotik::registerBuiltinPlugin({ "librobotik_hello_world.so",
//!     { { { "robotik_plugin_abi_version", ... }, ... } } });
//! @endcode
// ****************************************************************************
struct BuiltinPlugin
{
    //! File name of the library it replaces: "librobotik_hello_world.so".
    std::string_view library;
    //! The five functions of @c PluginABI.h.
    std::array<BuiltinSymbol, 5> symbols;
};

// ----------------------------------------------------------------------------
//! Adds a plugin to the table. Called by a static object of the plugin,
//! before @c main.
//! @param p_plugin The plugin; its texts must live as long as the program.
//! @return False when a plugin of this library name is already there.
// ----------------------------------------------------------------------------
bool registerBuiltinPlugin(BuiltinPlugin const& p_plugin);

// ----------------------------------------------------------------------------
//! @param p_library File name of the library ("librobotik_fly.so"), without
//!   its folder.
//! @return The plugin compiled under this name, or null.
// ----------------------------------------------------------------------------
[[nodiscard]] BuiltinPlugin const*
findBuiltinPlugin(std::string_view p_library);

// ----------------------------------------------------------------------------
//! @param p_plugin A plugin of the table.
//! @param p_name A symbol name of @c PluginABI.h.
//! @return Its function, or null when the plugin has no such symbol.
// ----------------------------------------------------------------------------
[[nodiscard]] BuiltinFunction builtinSymbol(BuiltinPlugin const& p_plugin,
                                            std::string_view p_name);

} // namespace robotik
