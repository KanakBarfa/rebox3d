// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "recording.h"
#include "replay.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct r3World r3World;

// Serialize the live world into buf, interning shape geometry into rec->registry.
// On success buf holds a self-contained snapshot image. Returns the byte count.
int r3SerializeWorld( r3World* world, r3RecBuffer* buf, r3Recording* rec );

// Overwrite a freshly-created (shell) world with the simulation state held in the
// snapshot image [data, size). Geometry references are resolved via the shared
// registry slots in rdr. Returns false on a corrupt or incompatible image.
bool r3DeserializeIntoShell( const uint8_t* data, int size, r3World* world, r3RecReader* rdr );
