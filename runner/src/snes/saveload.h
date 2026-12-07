#pragma once

#include <stddef.h>
#include <stdbool.h>

typedef struct SaveLoadInfo SaveLoadInfo;
typedef void SaveLoadInfoFunc(SaveLoadInfo *info, void *data, size_t data_size);
struct SaveLoadInfo {
  SaveLoadInfoFunc *func;
  /* Optional non-consuming lookahead, relative to the current load position.
   * NULL for saves and streams without lookahead. Never sets a read error. */
  bool (*peek)(SaveLoadInfo *info, size_t offset, void *data, size_t size);
  /* Set by the caller: true when the stream is being loaded (the machine is overwritten from it); false for a save, a hash, a count
   * and every other read of the machine. Code with host-side caches (the SA-1's loop engine) drops them on a load only. */
  bool loading;
};

//#define SL(x) sli->func(sli, &x, sizeof(x))
