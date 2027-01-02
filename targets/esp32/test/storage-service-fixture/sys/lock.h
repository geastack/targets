#pragma once
using _lock_t = int;
inline void _lock_acquire(_lock_t *) {}
inline void _lock_release(_lock_t *) {}
inline void _lock_close(_lock_t *) {}
