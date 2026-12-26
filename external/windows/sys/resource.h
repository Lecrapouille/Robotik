// SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
// Copyright (c) 2020-2026 Quentin Quadrat
//
// This file is part of RobotIK. See LICENSING.md for details.

// The memory limits of a process, for Kairos on Windows, which has neither
// this header nor sysconf(). Kairos reads them to choose how much memory a
// search may take: "no limit known" makes it use its own default. Only the
// build of Kairos sees this folder (external/external.mk).

#pragma once

#define RLIMIT_AS 9
#define RLIM_INFINITY (~0ULL)
#define _SC_PAGESIZE 30

struct rlimit
{
    unsigned long long rlim_cur;
    unsigned long long rlim_max;
};

static inline int getrlimit(int, struct rlimit*)
{
    return -1; // Not known.
}

static inline long sysconf(int)
{
    return 4096;
}
