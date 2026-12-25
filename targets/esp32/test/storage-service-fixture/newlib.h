#pragma once
// What the C library of the target has and a host's may lack.
#ifdef __cplusplus
#include <cstddef>
#include <cstring>
#include <new>
inline std::size_t gea_test_strlcpy(char *to, const char *from, std::size_t capacity) {
  const std::size_t length = std::strlen(from);
  if (capacity) {
    const std::size_t copied = length < capacity ? length : capacity - 1;
    std::memcpy(to, from, copied);
    to[copied] = 0;
  }
  return length;
}
#define strlcpy gea_test_strlcpy
#endif
#ifndef __ASSERT_FUNC
#define __ASSERT_FUNC __func__
#endif
