#ifndef _FLASH_UNPROTECT_H_
#define _FLASH_UNPROTECT_H_

// Clears flash status-register block protection if any is set.
// Must run before any NV or OTA flash write.
void flash_unprotect_if_locked(void);

#endif
