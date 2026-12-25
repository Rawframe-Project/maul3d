// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Sirac Ozmen
//
// Restore's check of each block of a snapshot by itself (src/state_check.c).

#ifndef MAUL3D_SRC_STATE_CHECK_H
#define MAUL3D_SRC_STATE_CHECK_H

#include "world_state.h"

// Checks the incoming blocks against the table before any of them lands:
// every index in range, every flag a flag, every count within its bound,
// every float finite. in holds every byte of the layout.
M3_NODISCARD bool m3StateValidate(const m3World* world, const m3StateLayout* layout,
                                  const uint8_t* in);

#endif
