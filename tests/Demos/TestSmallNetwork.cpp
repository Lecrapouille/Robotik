// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// demos/common/SmallNetwork.hpp: a learned policy read from an ONNX file and
// computed without ONNX Runtime.

#include "main.hpp"

#include "../../demos/common/SmallNetwork.hpp"

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using policy_support::SmallNetwork;

// -----------------------------------------------------------------------------
//! A field that holds bytes: its number, its length, the bytes.
static std::string field(unsigned p_number, std::string const& p_bytes)
{
    std::string out(1U, static_cast<char>((p_number << 3U) | 2U));
    std::size_t size = p_bytes.size();
    do
    {
        out += static_cast<char>((size & 0x7FU) | (size > 0x7FU ? 0x80U : 0U));
        size >>= 7U;
    } while (size != 0U);
    return out + p_bytes;
}

// -----------------------------------------------------------------------------
//! A field that holds a small integer.
static std::string field(unsigned p_number, unsigned p_value)
{
    return { static_cast<char>(p_number << 3U), static_cast<char>(p_value) };
}

// -----------------------------------------------------------------------------
//! A tensor of the graph.
static std::string tensor(std::string const& p_name,
                          std::vector<unsigned> const& p_sizes,
                          std::vector<float> const& p_values)
{
    std::string out;
    for (unsigned const size : p_sizes)
    {
        out += field(1U, size);
    }
    std::string raw(p_values.size() * sizeof(float), '\0');
    std::memcpy(raw.data(), p_values.data(), raw.size());
    return field(5U, out + field(2U, 1U) + field(8U, p_name) + field(9U, raw));
}

// -----------------------------------------------------------------------------
//! A layer of the graph.
static std::string layer(std::string const& p_type,
                         std::vector<std::string> const& p_inputs,
                         std::string const& p_output,
                         std::string const& p_option = {})
{
    std::string out;
    for (std::string const& input : p_inputs)
    {
        out += field(1U, input);
    }
    return field(1U, out + field(2U, p_output) + field(4U, p_type) + p_option);
}

// -----------------------------------------------------------------------------
//! Writes a model with this graph.
static std::filesystem::path model(std::string const& p_graph)
{
    std::filesystem::path const file =
        std::filesystem::path(testing::TempDir()) / "small.onnx";
    std::ofstream(file, std::ios::binary)
        << field(1U, 8U) << field(7U, p_graph);
    return file;
}

// -----------------------------------------------------------------------------
TEST(SmallNetwork, ComputesTheLayersOneAfterTheOther)
{
    // y = W x + b, then Elu, then one output. The weights of the first
    // matrix are written by row (transB), those of the second by column.
    std::string const by_row =
        field(5U, field(1U, std::string("transB")) + field(3U, 1U));
    SmallNetwork network(model(
        layer("Gemm", { "x", "w1", "b1" }, "h", by_row) +
        layer("Elu", { "h" }, "e") + layer("Gemm", { "e", "w2", "b2" }, "y") +
        tensor("w1", { 2U, 3U }, { 1.0F, 2.0F, 3.0F, -1.0F, 0.0F, -1.0F }) +
        tensor("b1", { 2U }, { 0.5F, 0.0F }) +
        tensor("w2", { 2U, 1U }, { 2.0F, 10.0F }) +
        tensor("b2", { 1U }, { -1.0F })));
    ASSERT_EQ(network.countInputs(), 3U);
    std::vector<float> const input{ 1.0F, 1.0F, 1.0F };
    std::span<float const> const output = network.run(input);
    ASSERT_EQ(output.size(), 1U);
    // h = (6.5, -2); e = (6.5, e^-2 - 1).
    EXPECT_NEAR(output[0], 2.0 * 6.5 + 10.0 * std::expm1(-2.0) - 1.0, 1e-5);
    EXPECT_FLOAT_EQ(network.run(input)[0], output[0]) << "no memory of a run";
    EXPECT_THROW((void)network.run(std::vector<float>(2U)),
                 std::invalid_argument);
}

// -----------------------------------------------------------------------------
TEST(SmallNetwork, RefusesWhatItCannotCompute)
{
    auto error = [](std::filesystem::path const& p_file) -> std::string
    {
        try
        {
            SmallNetwork const network(p_file);
        }
        catch (std::runtime_error const& what)
        {
            return what.what();
        }
        return {};
    };
    EXPECT_NE(error("nowhere.onnx").find("cannot read"), std::string::npos);
    EXPECT_NE(error(model(layer("Conv", { "x", "w" }, "y"))).find("Conv"),
              std::string::npos);
    EXPECT_NE(error(model("")).find("no layer"), std::string::npos);
    std::filesystem::path const cut =
        std::filesystem::path(testing::TempDir()) / "cut.onnx";
    std::ofstream(cut, std::ios::binary) << "\x3A\x7F" << "abc";
    EXPECT_NE(error(cut).find("ONNX"), std::string::npos);
    // Two matrices that do not fit together.
    std::string const graph = layer("Gemm", { "x", "w1", "b1" }, "h") +
                              layer("Gemm", { "h", "w1", "b1" }, "y") +
                              tensor("w1", { 2U, 1U }, { 1.0F, 1.0F }) +
                              tensor("b1", { 1U }, { 0.0F });
    EXPECT_NE(error(model(graph)).find("do not fit"), std::string::npos);
}
