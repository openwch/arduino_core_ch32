/*
  FlashStore: see FlashStore.h.

  The page: "CHFS", bytes used (2), then the records: kind (1), length of the name (1),
  size of the value (2), "group/name" without a 0, value.

  Created 23 December 2026 by medtty
*/

#include "FlashStore.h"
#include <EEPROM.h>

#define STORE_MAGIC 0x53464843UL  // "CHFS"
#define STORE_HEAD  6
#define REC_HEAD    4

static uint8_t *page(void)
{
  return EEPROM.getDataPtr();
}

static uint16_t get16(const uint8_t *p)
{
  return (uint16_t)(p[0] | (p[1] << 8));
}

static void put16(uint8_t *p, uint16_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

static uint16_t usedBytes(void)
{
  return get16(page() + 4);
}

static size_t recordSize(int at)
{
  return REC_HEAD + page()[at + 1] + get16(page() + at + 2);
}

// the header is ours and the records end exactly at the used size
static bool pageValid(void)
{
  uint32_t magic;
  memcpy(&magic, page(), 4);
  size_t end = usedBytes();
  if (magic != STORE_MAGIC || end < STORE_HEAD || end > EEPROM.length()) {
    return false;
  }
  size_t at = STORE_HEAD;
  while (at + REC_HEAD <= end) {
    at += recordSize(at);
  }
  return at == end;
}

static bool nameOk(const char *s)
{
  return s != nullptr && s[0] != 0 && strlen(s) <= 15;
}

static uint8_t fullName(const char *group, const char *name, char *out)
{
  size_t g = strlen(group), n = strlen(name);
  memcpy(out, group, g);
  out[g] = '/';
  memcpy(out + g + 1, name, n);
  return (uint8_t)(g + 1 + n);
}

static void cut(int at)
{
  uint8_t *p = page();
  size_t size = recordSize(at), end = usedBytes();
  memmove(p + at, p + at + size, end - at - size);
  memset(p + end - size, 0xFF, size);
  put16(p + 4, (uint16_t)(end - size));
}

bool FlashStore::begin(const char *group)
{
  _open = false;
  if (!nameOk(group) || strchr(group, '/')) {
    return false;
  }
  EEPROM.begin();
  if (EEPROM.length() == 0) {
    return false;  // the sketch is so big that it reaches the page
  }
  if (!pageValid()) {
    uint32_t magic = STORE_MAGIC;
    memset(page(), 0xFF, EEPROM.length());
    memcpy(page(), &magic, 4);
    put16(page() + 4, STORE_HEAD);  // written to the flash with the first put()
  }
  strcpy(_group, group);
  _open = true;
  return true;
}

int FlashStore::find(const char *name)
{
  if (!_open || !nameOk(name)) {
    return -1;
  }
  char full[32];
  uint8_t len = fullName(_group, name, full);
  size_t end = usedBytes();
  for (size_t at = STORE_HEAD; at < end; at += recordSize(at)) {
    if (page()[at + 1] == len && memcmp(page() + at + REC_HEAD, full, len) == 0) {
      return (int)at;
    }
  }
  return -1;
}

bool FlashStore::write(const char *name, Kind kind, const void *data, size_t size)
{
  if (!_open || !nameOk(name) || data == nullptr || size > EEPROM.length()) {
    return false;
  }
  char full[32];
  uint8_t len = fullName(_group, name, full);
  size_t oldSize = 0;
  int at = find(name);
  if (at >= 0) {
    const uint8_t *r = page() + at;
    if (r[0] == kind && get16(r + 2) == size && memcmp(r + REC_HEAD + len, data, size) == 0) {
      return true;  // no change, no flash write
    }
    oldSize = recordSize(at);
  }
  if (usedBytes() - oldSize + REC_HEAD + len + size > EEPROM.length()) {
    return false;   // no room: the old value stays
  }
  if (at >= 0) {
    cut(at);
  }
  size_t end = usedBytes();
  uint8_t *r = page() + end;
  r[0] = kind;
  r[1] = len;
  put16(r + 2, (uint16_t)size);
  memcpy(r + REC_HEAD, full, len);
  memcpy(r + REC_HEAD + len, data, size);
  put16(page() + 4, (uint16_t)(end + REC_HEAD + len + size));
  return EEPROM.commit();
}

bool FlashStore::read(const char *name, Kind kind, void *data, size_t size)
{
  int at = find(name);
  if (at < 0 || page()[at] != kind || get16(page() + at + 2) != size) {
    return false;
  }
  memcpy(data, page() + at + REC_HEAD + page()[at + 1], size);
  return true;
}

bool FlashStore::put(const char *name, const char *text)
{
  return text != nullptr && write(name, KIND_TEXT, text, strlen(text) + 1);
}

String FlashStore::get(const char *name, const char *defaultText)
{
  int at = find(name);
  if (at < 0 || page()[at] != KIND_TEXT) {
    return String(defaultText);
  }
  return String((const char *)(page() + at + REC_HEAD + page()[at + 1]));
}

size_t FlashStore::size(const char *name)
{
  int at = find(name);
  return at < 0 ? 0 : get16(page() + at + 2);
}

size_t FlashStore::getBytes(const char *name, void *data, size_t size)
{
  size_t n = this->size(name);
  return (n > 0 && n <= size && data != nullptr && read(name, KIND_BYTES, data, n)) ? n : 0;
}

bool FlashStore::remove(const char *name)
{
  int at = find(name);
  if (at < 0) {
    return false;
  }
  cut(at);
  return EEPROM.commit();
}

bool FlashStore::clear(void)
{
  if (!_open) {
    return false;
  }
  size_t g = strlen(_group);
  bool changed = false;
  for (size_t at = STORE_HEAD; at < usedBytes();) {
    const uint8_t *r = page() + at;
    if (r[1] > g && memcmp(r + REC_HEAD, _group, g) == 0 && r[REC_HEAD + g] == '/') {
      cut((int)at);
      changed = true;
    } else {
      at += recordSize(at);
    }
  }
  return changed ? EEPROM.commit() : true;
}

size_t FlashStore::freeBytes(void)
{
  return _open ? EEPROM.length() - usedBytes() : 0;
}
