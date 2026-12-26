// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file Os.hpp
//! What Linux, macOS, Windows and the web page do each in their own way.
//!
//! Os.cpp is the only file of the library that asks which system it is on:
//! the others call these functions.
//!
//! @par Contract
//! - Promises: nothing throws; a failure is an empty or null result.
//! - Not for the control cycle: these functions may allocate.
// ****************************************************************************

#pragma once

#include <ctime>
#include <filesystem>
#include <string>

namespace robotik::os
{

//! @return The folder of the running program; empty when it is unknown.
[[nodiscard]] std::filesystem::path getExecutableDirectory();

//! @return The date and the hour of a time, in the time zone of the computer.
[[nodiscard]] std::tm getLocalTime(std::time_t p_time) noexcept;

//! @param p_name Name of a shared library on Linux (@c libx.so).
//! @return Its name on this system (@c libx.dll, @c libx.dylib).
[[nodiscard]] std::string getLibraryName(std::string p_name);

// ----------------------------------------------------------------------------
//! Opens a shared library. Its code stays in memory for ever: the threads of
//! a dependency (OpenCV) may outlive the plugin.
//! @param p_error Why it does not open.
//! @return The library, or null.
// ----------------------------------------------------------------------------
[[nodiscard]] void* openLibrary(std::filesystem::path const& p_file,
                                std::string& p_error);

//! @return The address of a function of a library, or null with the reason.
[[nodiscard]] void*
findSymbol(void* p_library, char const* p_name, std::string& p_error);

//! @return False in the web page: a long work is then done at once.
[[nodiscard]] bool hasThreads() noexcept;

//! Closes a library opened by @ref openLibrary.
void closeLibrary(void* p_library);

} // namespace robotik::os
