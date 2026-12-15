# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The plugin Chatbot. Paths are relative to this directory.

TARGETS += robotik_chatbot
robotik_chatbot.DESCRIPTION := Tutorial plugin: talk to a robot through a language model
robotik_chatbot.SOURCES := src/*.cpp
$(eval $(call ROBOTIK_PLUGIN,robotik_chatbot,Chatbot))
