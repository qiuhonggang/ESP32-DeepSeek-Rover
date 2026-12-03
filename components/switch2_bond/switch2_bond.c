#include "switch2_bond.h"
#include "esp_random.h"
#include "psa/crypto.h"
#include <string.h>

void switch2_bond_begin(switch2_bond_t *bond)
{
    esp_fill_random(bond->key, sizeof(bond->key));
    esp_fill_random(bond->challenge, sizeof(bond->challenge));
}

void switch2_bond_derive(switch2_bond_t *bond, const uint8_t peer[16])
{
    uint8_t key[16];
    for (unsigned i = 0; i < sizeof(key); ++i) {
        key[15 - i] = bond->key[i] ^ peer[i];
    }
    memcpy(bond->key, key, sizeof(key));
}

bool switch2_bond_verify(const switch2_bond_t *bond, const uint8_t response[16])
{
    uint8_t block[16], expected[16];
    for (unsigned i = 0; i < sizeof(block); ++i) block[i] = bond->challenge[15 - i];
    if (psa_crypto_init() != PSA_SUCCESS) return false;
    psa_key_attributes_t attributes = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_usage_flags(&attributes, PSA_KEY_USAGE_ENCRYPT);
    psa_set_key_algorithm(&attributes, PSA_ALG_ECB_NO_PADDING);
    psa_set_key_type(&attributes, PSA_KEY_TYPE_AES);
    psa_set_key_bits(&attributes, 128);
    psa_key_id_t key_id = 0;
    psa_status_t status = psa_import_key(&attributes, bond->key, sizeof(bond->key), &key_id);
    psa_reset_key_attributes(&attributes);
    if (status != PSA_SUCCESS) return false;
    size_t length = 0;
    status = psa_cipher_encrypt(key_id, PSA_ALG_ECB_NO_PADDING, block, sizeof(block),
                                expected, sizeof(expected), &length);
    psa_destroy_key(key_id);
    return status == PSA_SUCCESS && length == sizeof(expected) &&
           memcmp(expected, response, sizeof(expected)) == 0;
}
