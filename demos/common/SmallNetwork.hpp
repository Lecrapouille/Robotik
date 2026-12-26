// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file SmallNetwork.hpp
//! Runs a small learned policy without any library: a chain of layers read
//! from an ONNX file.
//!
//! The policy that makes the humanoid walk is four matrices with a simple
//! function between them: the output of one is the input of the next. A
//! general engine (ONNX Runtime, 20 MB) is not needed for that, and does not
//! exist for the web page. This file reads the ONNX format (a list of
//! numbered fields, protobuf) and keeps the few it needs.
//!
//! @par Contract
//! - Promises: the same numbers as ONNX Runtime up to the rounding of a
//!   @c float. No allocation in @ref policy_support::SmallNetwork::run.
//! - Expects: a chain: @c Gemm (a matrix and an offset), @c Elu, @c Relu,
//!   @c Tanh. Networks for pictures (YOLOX) need ONNX Runtime.
//! - Errors: a file that cannot be read, or another kind of layer, is a
//!   @c std::runtime_error that names it.
// ****************************************************************************

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace policy_support
{

// ****************************************************************************
//! Reads the fields of a protobuf message, one after the other: a number, its
//! kind, its value. An unknown field is skipped by the caller.
//!
//! @code
//! for (Message message(bytes); message.next();)
//!     if (message.field == 7U) graph = message.bytes;
//! @endcode
// ****************************************************************************
class Message
{
public:

    explicit Message(std::string_view p_bytes) : m_left(p_bytes) {}

    // -------------------------------------------------------------------------
    //! Reads the next field.
    //! @return False at the end.
    //! @throws std::runtime_error for a file cut in the middle.
    // -------------------------------------------------------------------------
    bool next()
    {
        if (m_left.empty())
        {
            return false;
        }
        std::uint64_t const key = varint();
        field = static_cast<std::uint32_t>(key >> 3U);
        bytes = {};
        number = 0U;
        switch (key & 7U)
        {
            case 0U:
                number = varint();
                break;
            case 1U:
                bytes = take(8U);
                break;
            case 2U:
                bytes = take(varint());
                break;
            case 5U:
                bytes = take(4U);
                break;
            default:
                throw std::runtime_error("not an ONNX file");
        }
        return true;
    }

    //! @return The field as a @c float (kind 5).
    [[nodiscard]] float real() const
    {
        float value = 0.0F;
        if (bytes.size() == sizeof(value))
        {
            std::memcpy(&value, bytes.data(), sizeof(value));
        }
        return value;
    }

    std::uint32_t field = 0U;  //!< Its number in the format.
    std::uint64_t number = 0U; //!< Its value, for an integer.
    std::string_view bytes;    //!< Its value, for the others.

private:

    std::uint64_t varint()
    {
        std::uint64_t value = 0U;
        for (unsigned shift = 0U; shift < 64U; shift += 7U)
        {
            auto const byte = static_cast<unsigned char>(take(1U).front());
            value |= static_cast<std::uint64_t>(byte & 0x7FU) << shift;
            if ((byte & 0x80U) == 0U)
            {
                return value;
            }
        }
        throw std::runtime_error("not an ONNX file");
    }

    std::string_view take(std::uint64_t p_size)
    {
        if (p_size > m_left.size())
        {
            throw std::runtime_error("not an ONNX file, or cut");
        }
        std::string_view const taken = m_left.substr(0U, p_size);
        m_left.remove_prefix(p_size);
        return taken;
    }

    std::string_view m_left;
};

// ****************************************************************************
//! A learned policy: numbers in, numbers out (see the file comment).
//!
//! @code
//! policy_support::SmallNetwork walk("walk.onnx");
//! std::span<float const> actions = walk.run(observations);
//! @endcode
// ****************************************************************************
class SmallNetwork
{
public:

    //! @throws std::runtime_error when the file does not fit.
    explicit SmallNetwork(std::filesystem::path const& p_file)
    {
        std::ifstream stream(p_file, std::ios::binary);
        if (!stream)
        {
            throw std::runtime_error("cannot read the file");
        }
        std::string const content(std::istreambuf_iterator<char>(stream), {});
        for (Message model(content); model.next();)
        {
            if (model.field == 7U)
            {
                read(model.bytes);
            }
        }
        if (m_layers.empty() || m_layers.front().kind != Kind::Matrix)
        {
            throw std::runtime_error("no layer");
        }
    }

    // -------------------------------------------------------------------------
    //! @param p_input As many numbers as @ref countInputs.
    //! @return The outputs, valid until the next call.
    // -------------------------------------------------------------------------
    [[nodiscard]] std::span<float const> run(std::span<float const> p_input)
    {
        if (p_input.size() != countInputs())
        {
            throw std::invalid_argument("SmallNetwork: wrong size of input");
        }
        std::ranges::copy(p_input, m_in.begin());
        std::size_t size = p_input.size();
        for (Layer const& layer : m_layers)
        {
            if (layer.kind == Kind::Matrix)
            {
                size = layer.outputs;
                for (std::size_t o = 0U; o < size; ++o)
                {
                    m_out[o] = layer.offsets[o] + dot(layer, o);
                }
                std::swap(m_in, m_out);
                continue;
            }
            for (float& value : std::span(m_in).first(size))
            {
                value = bend(layer, value);
            }
        }
        return std::span<float const>(m_in).first(size);
    }

    //! @return How many numbers the policy reads.
    [[nodiscard]] std::size_t countInputs() const
    {
        return m_layers.front().inputs;
    }

private:

    enum class Kind : std::uint8_t
    {
        Matrix, //!< y = W x + b.
        Elu,    //!< x above zero, else alpha (e^x - 1).
        Relu,   //!< x above zero, else 0.
        Tanh,   //!< Hyperbolic tangent.
    };

    struct Layer
    {
        Kind kind = Kind::Matrix;
        std::size_t inputs = 0U;
        std::size_t outputs = 0U;
        std::vector<float> weights{}; //!< One row per output.
        std::vector<float> offsets{};
        float alpha = 1.0F; //!< Of @c Elu.
    };

    //! Numbers of the file, with their sizes.
    struct Tensor
    {
        std::vector<std::size_t> sizes{};
        std::vector<float> values{};
    };

    //! One output of a matrix, without its offset.
    [[nodiscard]] float dot(Layer const& p_layer, std::size_t p_output) const
    {
        float const* const row =
            p_layer.weights.data() + p_output * p_layer.inputs;
        // Eight sums side by side: the compiler computes them together.
        float sums[8] = {};
        std::size_t i = 0U;
        for (; i + 8U <= p_layer.inputs; i += 8U)
        {
            for (std::size_t k = 0U; k < 8U; ++k)
            {
                sums[k] += row[i + k] * m_in[i + k];
            }
        }
        float sum = 0.0F;
        for (float const part : sums)
        {
            sum += part;
        }
        for (; i < p_layer.inputs; ++i)
        {
            sum += row[i] * m_in[i];
        }
        return sum;
    }

    static float bend(Layer const& p_layer, float p_value)
    {
        switch (p_layer.kind)
        {
            case Kind::Elu:
                return p_value > 0.0F ? p_value
                                      : p_layer.alpha * std::expm1(p_value);
            case Kind::Relu:
                return std::max(p_value, 0.0F);
            case Kind::Tanh:
                return std::tanh(p_value);
            case Kind::Matrix:
                break;
        }
        return p_value;
    }

    //! Reads the graph: its tensors, then its layers in their order.
    void read(std::string_view p_graph)
    {
        std::map<std::string, Tensor, std::less<>> tensors;
        for (Message graph(p_graph); graph.next();)
        {
            if (graph.field == 5U)
            {
                readTensor(graph.bytes, tensors);
            }
        }
        std::string last;
        for (Message graph(p_graph); graph.next();)
        {
            if (graph.field == 1U)
            {
                last = readLayer(graph.bytes, tensors, last);
            }
        }
        std::size_t widest = 0U;
        std::size_t size = 0U;
        for (Layer const& layer : m_layers)
        {
            if (layer.kind != Kind::Matrix)
            {
                continue;
            }
            if (size != 0U && layer.inputs != size)
            {
                throw std::runtime_error("the layers do not fit together");
            }
            size = layer.outputs;
            widest = std::max({ widest, layer.inputs, layer.outputs });
        }
        m_in.assign(widest, 0.0F);
        m_out.assign(widest, 0.0F);
    }

    static void
    readTensor(std::string_view p_bytes,
               std::map<std::string, Tensor, std::less<>>& p_tensors)
    {
        constexpr std::uint64_t FLOAT = 1U;
        Tensor tensor;
        std::string name;
        std::uint64_t type = 0U;
        std::string_view raw;
        for (Message field(p_bytes); field.next();)
        {
            switch (field.field)
            {
                case 1U:
                    if (!field.bytes.empty())
                    {
                        throw std::runtime_error("sizes written together");
                    }
                    tensor.sizes.push_back(field.number);
                    break;
                case 2U:
                    type = field.number;
                    break;
                case 8U:
                    name = field.bytes;
                    break;
                case 4U:
                case 9U:
                    raw = field.bytes;
                    break;
                default:
                    break;
            }
        }
        if (type != FLOAT)
        {
            return; // An integer of the export (a shape): not used here.
        }
        tensor.values.resize(raw.size() / sizeof(float));
        std::memcpy(tensor.values.data(),
                    raw.data(),
                    tensor.values.size() * sizeof(float));
        p_tensors.emplace(std::move(name), std::move(tensor));
    }

    //! @param p_last Output of the layer before; empty for the first one.
    //! @return Name of the output of this layer.
    std::string
    readLayer(std::string_view p_bytes,
              std::map<std::string, Tensor, std::less<>> const& p_tensors,
              std::string const& p_last)
    {
        std::vector<std::string> inputs;
        std::string output;
        std::string type;
        std::map<std::string, float, std::less<>> options;
        for (Message field(p_bytes); field.next();)
        {
            switch (field.field)
            {
                case 1U:
                    inputs.emplace_back(field.bytes);
                    break;
                case 2U:
                    output = field.bytes;
                    break;
                case 4U:
                    type = field.bytes;
                    break;
                case 5U:
                    readOption(field.bytes, options);
                    break;
                default:
                    break;
            }
        }
        if (inputs.empty() || (!p_last.empty() && inputs.front() != p_last))
        {
            throw std::runtime_error("the layer " + type +
                                     " does not follow the one before");
        }
        auto option = [&options](char const* p_name, float p_default)
        {
            auto const found = options.find(p_name);
            return found == options.end() ? p_default : found->second;
        };
        Layer layer;
        if (type == "Gemm")
        {
            if (inputs.size() != 3U || option("transA", 0.0F) != 0.0F ||
                option("alpha", 1.0F) != 1.0F || option("beta", 1.0F) != 1.0F)
            {
                throw std::runtime_error("a Gemm with options not read here");
            }
            Tensor const& weights = p_tensors.at(inputs[1]);
            Tensor const& offsets = p_tensors.at(inputs[2]);
            bool const turned = option("transB", 0.0F) != 0.0F;
            if (weights.sizes.size() != 2U)
            {
                throw std::runtime_error("a Gemm without matrix");
            }
            layer.outputs = weights.sizes[turned ? 0U : 1U];
            layer.inputs = weights.sizes[turned ? 1U : 0U];
            if (weights.values.size() != layer.inputs * layer.outputs ||
                offsets.values.size() != layer.outputs)
            {
                throw std::runtime_error("a Gemm with a wrong size");
            }
            layer.offsets = offsets.values;
            layer.weights = weights.values;
            for (std::size_t o = 0U; !turned && o < layer.outputs; ++o)
            {
                for (std::size_t i = 0U; i < layer.inputs; ++i)
                {
                    layer.weights[o * layer.inputs + i] =
                        weights.values[i * layer.outputs + o];
                }
            }
        }
        else if (type == "Elu")
        {
            layer.kind = Kind::Elu;
            layer.alpha = option("alpha", 1.0F);
        }
        else if (type == "Relu" || type == "Tanh")
        {
            layer.kind = type == "Relu" ? Kind::Relu : Kind::Tanh;
        }
        else
        {
            throw std::runtime_error("the layer " + type +
                                     " needs ONNX Runtime");
        }
        m_layers.push_back(std::move(layer));
        return output;
    }

    static void readOption(std::string_view p_bytes,
                           std::map<std::string, float, std::less<>>& p_options)
    {
        std::string name;
        float value = 0.0F;
        for (Message field(p_bytes); field.next();)
        {
            if (field.field == 1U)
            {
                name = field.bytes;
            }
            else if (field.field == 2U)
            {
                value = field.real();
            }
            else if (field.field == 3U)
            {
                value = static_cast<float>(field.number);
            }
        }
        p_options[name] = value;
    }

    std::vector<Layer> m_layers;
    std::vector<float> m_in;  //!< Of the layer being computed.
    std::vector<float> m_out; //!< Then swapped with @ref m_in.
};

} // namespace policy_support
