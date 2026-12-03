#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t key[16];        // Host contribution until exchange, then BTstack's big-endian LTK.
    uint8_t challenge[16];  // Nintendo wire order.
} switch2_bond_t;

void switch2_bond_begin(switch2_bond_t *bond);
void switch2_bond_derive(switch2_bond_t *bond, const uint8_t peer[16]);
bool switch2_bond_verify(const switch2_bond_t *bond, const uint8_t response[16]);
