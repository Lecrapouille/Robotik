// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Common/Os.hpp"

#include <cstdint>
#include <system_error>

#if defined(_WIN32)
#    define WIN32_LEAN_AND_MEAN
#    include <windows.h>
#else
#    include <dlfcn.h>
#    if defined(__APPLE__)
#        include <mach-o/dyld.h>
#    endif
#endif

namespace robotik::os
{

#if defined(_WIN32)

// -----------------------------------------------------------------------------
std::filesystem::path getExecutableDirectory()
{
    wchar_t path[4096];
    DWORD const size = GetModuleFileNameW(nullptr, path, 4096U);
    return std::filesystem::path(path, path + size).parent_path();
}

// -----------------------------------------------------------------------------
std::tm getLocalTime(std::time_t p_time) noexcept
{
    std::tm local{};
    localtime_s(&local, &p_time);
    return local;
}

// -----------------------------------------------------------------------------
std::string getLibraryName(std::string p_name)
{
    return std::filesystem::path(p_name).replace_extension(".dll").string();
}

// -----------------------------------------------------------------------------
void* openLibrary(std::filesystem::path const& p_file, std::string& p_error)
{
    HMODULE const library = LoadLibraryW(p_file.c_str());
    if (library == nullptr)
    {
        p_error = "cannot load " + p_file.string() + ": Windows error " +
                  std::to_string(GetLastError());
    }
    return library;
}

// -----------------------------------------------------------------------------
void* findSymbol(void* p_library, char const* p_name, std::string& p_error)
{
    auto* const address = reinterpret_cast<void*>(
        GetProcAddress(static_cast<HMODULE>(p_library), p_name));
    if (address == nullptr)
    {
        p_error = std::string("missing symbol ") + p_name;
    }
    return address;
}

// -----------------------------------------------------------------------------
void closeLibrary(void* /*p_library*/)
{
    // The code must stay in memory: FreeLibrary would remove it.
}

#else

// -----------------------------------------------------------------------------
std::filesystem::path getExecutableDirectory()
{
    std::error_code error;
#    if defined(__EMSCRIPTEN__)
    return "/"; // The files of the page.
#    elif defined(__APPLE__)
    char path[4096];
    std::uint32_t size = sizeof(path);
    if (_NSGetExecutablePath(path, &size) != 0)
    {
        return {};
    }
    return std::filesystem::canonical(path, error).parent_path();
#    else
    return std::filesystem::read_symlink("/proc/self/exe", error).parent_path();
#    endif
}

// -----------------------------------------------------------------------------
std::tm getLocalTime(std::time_t p_time) noexcept
{
    std::tm local{};
    localtime_r(&p_time, &local);
    return local;
}

// -----------------------------------------------------------------------------
std::string getLibraryName(std::string p_name)
{
#    if defined(__APPLE__)
    return std::filesystem::path(p_name).replace_extension(".dylib").string();
#    else
    return p_name;
#    endif
}

// -----------------------------------------------------------------------------
void* openLibrary(std::filesystem::path const& p_file, std::string& p_error)
{
#    if defined(__EMSCRIPTEN__)
    p_error = p_file.string() + " is not in the web build";
    return nullptr;
#    else
    void* const library =
        dlopen(p_file.c_str(), RTLD_NOW | RTLD_LOCAL | RTLD_NODELETE);
    if (library == nullptr)
    {
        char const* const why = dlerror();
        p_error = why != nullptr ? why : "dlopen failed";
    }
    return library;
#    endif
}

// -----------------------------------------------------------------------------
void* findSymbol(void* p_library, char const* p_name, std::string& p_error)
{
    void* const address = dlsym(p_library, p_name);
    if (address == nullptr)
    {
        p_error = std::string("missing symbol ") + p_name;
    }
    return address;
}

// -----------------------------------------------------------------------------
void closeLibrary(void* p_library)
{
    dlclose(p_library);
}

#endif

// -----------------------------------------------------------------------------
bool hasThreads() noexcept
{
#if defined(__EMSCRIPTEN__)
    return false;
#else
    return true;
#endif
}

} // namespace robotik::os
