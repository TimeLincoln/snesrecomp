/* Test-only stand-in for recomp-mod-core's rmod_sha256_bytes (src/runtime.cpp, C++), which
 * runner/src/sha256.c calls. Harnesses that link sha256.c without the mod runtime add this file
 * and -Iexternal/shared-cores/recomp-mod-core/include; it uses the pure-C SHA-256 beside it. The definition is weak so a wrapper that
 * injects its own stand-in (the CI compiler wrapper does) does not collide with it. */
#include <stddef.h>
#include <stdint.h>
#include "../../external/shared-cores/recomp-mod-core/src/rmod_sha256.c"
__attribute__((weak)) int rmod_sha256_bytes(const void *data, size_t size, uint8_t out[32]) {
  if (!out || (!data && size)) return -1;
  rmod_sha256_compute((const uint8_t *)data, size, out);
  return 0;
}
