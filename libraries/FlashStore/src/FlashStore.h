/*
  FlashStore: keeps named values in the chip's flash through resets and power-off.

    FlashStore store;
    store.begin("motor");
    store.put("speed", 5);
    int speed = store.get("speed", 0);   // 0 if there is none

  Group and value names: 1 to 15 characters, no '/' in the group name. A value is read back
  with the type it was stored with; with another type get() returns the default.
  Everything is in the 1 KB page of the EEPROM library, at the end of the flash: do not use
  EEPROM in the same sketch. put(), remove() and clear() write the page at once (a value that
  did not change is not written again). Flash wears out: do not put() in a fast loop.

  Created 23 December 2026 by medtty
*/

#ifndef FlashStore_h
#define FlashStore_h

#include <type_traits>
#include <Arduino.h>

#if defined(CH32V00x) || defined(CH32VM00X)
#error "FlashStore: the V00x and VM00X have no flash page for it"
#endif

class FlashStore {
  public:
    bool begin(const char *group);
    void end(void) { _open = false; }

    // numbers, bool, enums and plain structs
    template <typename T>
    typename std::enable_if<std::is_trivially_copyable<T>::value && !std::is_pointer<T>::value &&
                            !std::is_array<T>::value, bool>::type
    put(const char *name, const T &value)
    {
      return write(name, kindOf<T>(), &value, sizeof(T));
    }
    template <typename T>
    typename std::enable_if<std::is_trivially_copyable<T>::value && !std::is_pointer<T>::value, T>::type
    get(const char *name, T defaultValue)
    {
      read(name, kindOf<T>(), &defaultValue, sizeof(T));
      return defaultValue;
    }

    bool put(const char *name, const char *text);
    bool put(const char *name, const String &text) { return put(name, text.c_str()); }
    String get(const char *name, const char *defaultText);
    String get(const char *name, const String &defaultText) { return get(name, defaultText.c_str()); }

    bool putBytes(const char *name, const void *data, size_t size) { return write(name, KIND_BYTES, data, size); }
    size_t getBytes(const char *name, void *data, size_t size);  // bytes copied; 0 if none or it doesn't fit

    bool has(const char *name) { return find(name) >= 0; }
    size_t size(const char *name);   // bytes the value takes, 0 if there is none
    bool remove(const char *name);
    bool clear(void);                // every value of this group
    size_t freeBytes(void);

  private:
    enum Kind : uint8_t { KIND_INT = 1, KIND_FLOAT, KIND_TEXT, KIND_BYTES };

    template <typename T> static Kind kindOf(void)
    {
      return std::is_floating_point<T>::value ? KIND_FLOAT :
             (std::is_integral<T>::value || std::is_enum<T>::value) ? KIND_INT : KIND_BYTES;
    }

    int find(const char *name);
    bool write(const char *name, Kind kind, const void *data, size_t size);
    bool read(const char *name, Kind kind, void *data, size_t size);

    char _group[16] = {0};
    bool _open = false;
};

#endif
