# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The language models over HTTP (OpenAI chat format, Anthropic Messages):
# an option of the program, not of the core nor of a plugin. The hosts link
# it and call robotik::addHttpLanguageModels(); cpp-httplib, OpenSSL and
# nlohmann/json stay private to it. Desktop only: the web page has no
# thread. Paths are relative to this directory.

ifneq ($(TARGET_OS),Emscripten)
    TARGETS += robotik-llm-http
    robotik-llm-http.TYPE := shared
    robotik-llm-http.DESCRIPTION := Language models over HTTP for the dialog of a mission
    robotik-llm-http.SOURCES := HttpLanguageModels.cpp
    robotik-llm-http.PUBLIC_INCLUDES := .
    robotik-llm-http.PUBLIC_DEFINES := ROBOTIK_HAS_LLM_HTTP=1
    robotik-llm-http.DEFINES := CPPHTTPLIB_OPENSSL_SUPPORT
    robotik-llm-http.DEPENDS := robotik-autonomy cpp-httplib json
    robotik-llm-http.PKG_CONFIG := openssl
    # cpp-httplib reads the certificates of the system.
    ifeq ($(TARGET_OS),Darwin)
        robotik-llm-http.LIBS := -framework CoreFoundation -framework Security
    else ifeq ($(TARGET_OS),Windows)
        robotik-llm-http.LIBS := -lws2_32 -lcrypt32
    endif
endif
