#pragma once
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <initializer_list>

namespace HAInput {
inline bool volume(const char* text, float& value) {
  if (!text || !*text) return false;
  char* end = nullptr;
  const float parsed = strtof(text, &end);
  if (end == text || *end || !std::isfinite(parsed) || parsed < 0 || parsed > 20000) return false;
  value = parsed;
  return true;
}
inline bool mode(const char* text, uint8_t& value) {
  if (!text) return false;
  if (!strcmp(text, "custom")) value = 0;
  else if (!strcmp(text, "interval")) value = 1;
  else if (!strcmp(text, "never")) value = 2;
  else return false;
  return true;
}
inline bool interval(const char* text, uint8_t& value) {
  if (!text) return false;
  const unsigned allowed[] = {1, 2, 3, 4, 6, 8, 12, 24};
  char* end = nullptr;
  const long parsed = strtol(text, &end, 10);
  if (end == text || *end) return false;
  for (unsigned h : allowed) if (parsed == h) { value = h; return true; }
  return false;
}
inline bool anchor(const char* text, uint16_t& value) {
  if (!text || strlen(text) != 5 || text[2] != ':') return false;
  for (unsigned i : {0u, 1u, 3u, 4u}) if (text[i] < '0' || text[i] > '9') return false;
  const unsigned h = (text[0]-'0')*10 + text[1]-'0';
  const unsigned m = (text[3]-'0')*10 + text[4]-'0';
  if (h > 23 || m > 59) return false;
  value = h*60 + m;
  return true;
}
}
