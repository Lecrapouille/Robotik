// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

#include "RobotIK/Robot/Calibration.hpp"

#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <sstream>

namespace robotik
{

// -----------------------------------------------------------------------------
//! @return The rest of a line, without the spaces around it.
static std::string restOf(std::istream& p_line)
{
    std::string rest;
    std::getline(p_line >> std::ws, rest);
    std::size_t const last = rest.find_last_not_of(" \t\r");
    return last == std::string::npos ? std::string() : rest.substr(0, last + 1U);
}

// -----------------------------------------------------------------------------
//! Reads what follows the word @c offset.
static Result<void> readOffset(std::istream& p_line, JointPosture& p_offsets)
{
    std::string joint;
    double value = 0.0;
    std::string unit;
    if (!(p_line >> joint >> value >> unit) || !std::isfinite(value) ||
        !restOf(p_line).empty())
    {
        return failure("expected 'offset <joint> <number> <rad or m>'");
    }
    if (p_offsets.angles.contains(joint) || p_offsets.lengths.contains(joint))
    {
        return failure("joint '" + joint + "' is written two times");
    }
    if (unit == "rad")
    {
        p_offsets.set(joint, Radians(value));
    }
    else if (unit == "m")
    {
        p_offsets.set(joint, Length(value));
    }
    else
    {
        return failure("unknown unit '" + unit + "': write rad or m");
    }
    return success();
}

// -----------------------------------------------------------------------------
//! Reads one line; an empty line or a comment changes nothing.
static Result<void> readLine(std::string const& p_text, Calibration& p_into)
{
    std::istringstream line(p_text);
    line.imbue(std::locale::classic());
    std::string word;
    if (!(line >> word) || word.front() == '#')
    {
        return success();
    }
    if (word == "offset")
    {
        return readOffset(line, p_into.offsets);
    }
    if (word != "model" && word != "serial")
    {
        return failure("unknown word '" + word +
                       "': write model, serial or offset");
    }
    std::string& value = word == "model" ? p_into.model : p_into.serial;
    if (!value.empty())
    {
        return failure("'" + word + "' is written two times");
    }
    value = restOf(line);
    if (value.empty())
    {
        return failure("'" + word + "' has no value");
    }
    return success();
}

// -----------------------------------------------------------------------------
Result<Calibration> parseCalibration(std::string const& p_text)
{
    Calibration calibration;
    std::istringstream text(p_text);
    std::string line;
    for (int number = 1; std::getline(text, line); ++number)
    {
        if (Result<void> const read = readLine(line, calibration); !read)
        {
            return failure("calibration, line " + std::to_string(number) + ": " +
                           read.error());
        }
    }
    if (calibration.model.empty())
    {
        return failure("calibration: the line 'model <name>' is missing");
    }
    return calibration;
}

// -----------------------------------------------------------------------------
Result<Calibration> loadCalibration(std::filesystem::path const& p_file)
{
    std::ifstream file(p_file);
    std::ostringstream text;
    if (!file || !(text << file.rdbuf()))
    {
        return failure("cannot read the calibration '" + p_file.string() + "'");
    }
    return parseCalibration(text.str());
}

// -----------------------------------------------------------------------------
//! Writes the offsets of one table, sorted: the same robot, the same text.
template <class Table>
static void
writeOffsets(std::ostream& p_out, Table const& p_offsets, char const* p_unit)
{
    std::map<std::string, double> sorted;
    for (auto const& [joint, offset] : p_offsets)
    {
        sorted.emplace(joint, offset.value());
    }
    for (auto const& [joint, offset] : sorted)
    {
        p_out << "offset " << joint << ' ' << offset << ' ' << p_unit << '\n';
    }
}

// -----------------------------------------------------------------------------
std::string toText(Calibration const& p_calibration)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out.precision(std::numeric_limits<double>::max_digits10);
    out << "model " << p_calibration.model << '\n';
    if (!p_calibration.serial.empty())
    {
        out << "serial " << p_calibration.serial << '\n';
    }
    writeOffsets(out, p_calibration.offsets.angles, "rad");
    writeOffsets(out, p_calibration.offsets.lengths, "m");
    return out.str();
}

} // namespace robotik
