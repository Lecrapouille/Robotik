// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file PolicyRuntime.hpp
//! Numeric contract input and one-thread ONNX execution shared by walking demos.
//! @par Contract
//! The policy owns its input layout and its history. This helper keeps the
//! model alive and runs one input and one output tensor on the calling thread.
// ****************************************************************************

#pragma once

#include "RobotIK/Simulation/Config/ConfigNode.hpp"
#include <onnxruntime_cxx_api.h>

#include <cstdint>
#include <filesystem>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace policy_support
{
//! Reads a policy contract array and reports a wrong shape or value.
inline std::vector<double> numbers(robotik::ConfigNode const& p_node,
                                   std::string_view p_key,
                                   std::size_t p_size)
{
    std::vector<double> values;
    for (robotik::ConfigNode const& item : p_node.at(p_key).items())
    {
        std::optional<double> const value = item.asNumber();
        if (!value)
        {
            throw std::runtime_error("walk." + std::string(p_key) +
                                     ": not a number");
        }
        values.push_back(*value);
    }
    if (values.size() != p_size)
    {
        throw std::runtime_error("walk." + std::string(p_key) + ": " +
                                 std::to_string(values.size()) +
                                 " values for " + std::to_string(p_size) +
                                 " joints");
    }
    return values;
}

// ****************************************************************************
//! An ONNX model shared only at the execution boundary of demo policies.
//! @code
//! policy_support::Session session(model_file, "walking");
//! auto output = session.run(observations, shape);
//! @endcode
// ****************************************************************************
class Session
{
public:

    Session(std::filesystem::path const& p_model, char const* p_name)
        : m_env(ORT_LOGGING_LEVEL_WARNING, p_name),
          m_session(m_env, p_model.c_str(), options()),
          m_memory(
              Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
    {
        Ort::AllocatorWithDefaultOptions allocator;
        m_input = m_session.GetInputNameAllocated(0, allocator).get();
        m_output = m_session.GetOutputNameAllocated(0, allocator).get();
    }

    //! Executes one batch; the returned tensors own their output memory.
    [[nodiscard]] std::vector<Ort::Value>
    run(std::span<float> p_values, std::span<std::int64_t const> p_shape)
    {
        Ort::Value input = Ort::Value::CreateTensor<float>(m_memory,
                                                           p_values.data(),
                                                           p_values.size(),
                                                           p_shape.data(),
                                                           p_shape.size());
        char const* const inputs[] = { m_input.c_str() };
        char const* const outputs[] = { m_output.c_str() };
        return m_session.Run(
            Ort::RunOptions{ nullptr }, inputs, &input, 1U, outputs, 1U);
    }

    //! Declared graph shape, for the policy-specific contract validation.
    [[nodiscard]] std::vector<std::int64_t> getInputShape() const
    {
        return m_session.GetInputTypeInfo(0)
            .GetTensorTypeAndShapeInfo()
            .GetShape();
    }

    //! Declared graph shape, for the policy-specific contract validation.
    [[nodiscard]] std::vector<std::int64_t> getOutputShape() const
    {
        return m_session.GetOutputTypeInfo(0)
            .GetTensorTypeAndShapeInfo()
            .GetShape();
    }

private:

    //! A small policy is faster on the caller thread than in a thread pool.
    [[nodiscard]] static Ort::SessionOptions options()
    {
        Ort::SessionOptions options;
        options.SetIntraOpNumThreads(1);
        options.SetInterOpNumThreads(1);
        return options;
    }

    Ort::Env m_env;
    Ort::Session m_session;
    Ort::MemoryInfo m_memory;
    std::string m_input;
    std::string m_output;
};
} // namespace policy_support
