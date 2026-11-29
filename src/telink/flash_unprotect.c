/*** Clears flash block protection left in the flash status register.
 *
 * The status register Block Protect bits are non-volatile. When they are
 * set, page program and sector erase in the protected range silently do
 * nothing, so NV writes (network info at 0x34000, app data at 0x7A000) never
 * persist and the device forgets its network on every cold boot.
 *
 * Telink SDK V3.6.8.6 cleared them on every boot for ZBIT flash
 * ("add it for the flash which sr is expired"). SDK V3.7.x removed that call
 * and only manages protection under FLASH_PROTECT_ENABLE, which this project
 * does not use, so devices with protection bits set (seen on 512KB
 * TLSR8253 boards) stopped saving NV after the SDK upgrade.
 *
 * The status register is only written when a protect bit is actually set,
 * so a healthy device never wears it.
 */
#include "flash_unprotect.h"

#pragma pack(push, 1)
#include "tl_common.h"
#include "chip_8258/flash/flash_type.h"
#pragma pack(pop)

typedef struct {
    u32 mid;
    unsigned int (*get_lock_block)(void);
    unsigned char (*unlock)(void);
} flash_unprotect_ops_t;

static const flash_unprotect_ops_t flash_unprotect_ops[] = {
    { 0x13325e,  flash_get_lock_block_mid13325e,  flash_unlock_mid13325e  },
    { 0x14325e,  flash_get_lock_block_mid14325e,  flash_unlock_mid14325e  },
    { 0x1060c8,  flash_get_lock_block_mid1060c8,  flash_unlock_mid1060c8  },
    { 0x1360c8,  flash_get_lock_block_mid1360c8,  flash_unlock_mid1360c8  },
    { 0x1460c8,  flash_get_lock_block_mid1460c8,  flash_unlock_mid1460c8  },
    { 0x11460c8, flash_get_lock_block_mid011460c8, flash_unlock_mid011460c8 },
    { 0x134051,  flash_get_lock_block_mid134051,  flash_unlock_mid134051  },
    { 0x136085,  flash_get_lock_block_mid136085,  flash_unlock_mid136085  },
    { 0x1360eb,  flash_get_lock_block_mid1360eb,  flash_unlock_mid1360eb  },
};

void flash_unprotect_if_locked(void) {
    u32 mid = flash_read_mid();

    for (u32 i = 0; i < sizeof(flash_unprotect_ops) / sizeof(flash_unprotect_ops[0]); i++) {
        if (flash_unprotect_ops[i].mid == mid) {
            if (flash_unprotect_ops[i].get_lock_block() != 0) {
                flash_unprotect_ops[i].unlock();
            }
            return;
        }
    }
}
