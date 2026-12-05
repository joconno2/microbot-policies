// Flash storage stub: one file per key under the directory named by MB_NVS.
#ifndef PREFERENCES_STUB_H
#define PREFERENCES_STUB_H
#include "Arduino.h"
class Preferences {
 public:
  bool begin(const char *ns, bool readOnly);
  size_t getBytesLength(const char *key);
  size_t getBytes(const char *key, void *buf, size_t maxLen);
  size_t putBytes(const char *key, const void *buf, size_t len);
};
#endif
