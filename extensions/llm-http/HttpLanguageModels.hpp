// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. It is available under the GNU GPL v3 or,
// for users who cannot use the GPL, under a commercial license.
// See LICENSING.md for details.

// ****************************************************************************
//! @file HttpLanguageModels.hpp
//! The language models a dialog talks to over HTTP, as an option of the
//! program: the library robotik-llm-http. The hosts (robotik-run,
//! robotik-sim) link it; an application in C++ links it when its robot talks
//! to a model on a server. A plugin never links it: the model is chosen by
//! the @c x.llm.yaml and the host, not by the code of the job.
//!
//! @code
//! int main()
//! {
//!     robotik::addHttpLanguageModels(); // before the first mission opens
//!     ...
//! }
//! @endcode
//!
//! @par Contract
//! - Promises: the providers @c openai (OpenAI, Ollama, llama.cpp server,
//!   vLLM) and @c anthropic (Claude). A model never blocks the mission: one
//!   worker thread per model sends the requests in order. Network errors,
//!   HTTP errors, refusals and replies that cannot be read come back as a
//!   failed @c Result from @c poll. The key is read from the environment
//!   variable @c LlmSpec::api_key_env, never from a file. A cancelled
//!   request ends at once and its reply is neither kept nor recorded.
//! - Expects: cpp-httplib with OpenSSL, and nlohmann/json, private to the
//!   library. Desktop only: the web page has no thread (it keeps the
//!   scripted model).
//! - Limits: no streaming; a thinking model (Qwen3) gives its tool call after
//!   its thinking, which can take tens of seconds on a small GPU. The
//!   environment variable @c ROBOTIK_LLM_TRACE writes each request and reply
//!   on the error stream.
// ****************************************************************************

#pragma once

#include <string_view>

namespace robotik
{

//! The provider of the OpenAI chat format (OpenAI, Ollama, llama.cpp, vLLM).
inline constexpr std::string_view OPENAI_PROVIDER = "openai";
//! The provider of the Anthropic Messages API (Claude).
inline constexpr std::string_view ANTHROPIC_PROVIDER = "anthropic";

// ----------------------------------------------------------------------------
//! Offers the providers @ref OPENAI_PROVIDER and @ref ANTHROPIC_PROVIDER to
//! every mission of the program (@c robotik::addLanguageModelProvider). A
//! second call does nothing.
// ----------------------------------------------------------------------------
void addHttpLanguageModels();

} // namespace robotik
