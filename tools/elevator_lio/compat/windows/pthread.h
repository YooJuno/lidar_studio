// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include <cerrno>
#include <mutex>
#include <thread>

// ikd-tree uses this small subset of POSIX threads.
using pthread_t = std::thread;
using pthread_mutex_t = std::mutex;
inline int pthread_mutex_init(pthread_mutex_t *, const void *) {return 0;}
inline int pthread_mutex_destroy(pthread_mutex_t *) {return 0;}
inline int pthread_mutex_lock(pthread_mutex_t * mutex) {mutex->lock();return 0;}
inline int pthread_mutex_unlock(pthread_mutex_t * mutex) {mutex->unlock();return 0;}
inline int pthread_mutex_trylock(pthread_mutex_t * mutex) {return mutex->try_lock() ? 0 : EBUSY;}
inline int pthread_create(pthread_t * thread, const void *, void * (*run)(void *), void * data) {
  try {*thread=std::thread(run,data);return 0;}
  catch (const std::system_error &) {return EAGAIN;}
}
inline int pthread_join(pthread_t & thread, void **) {
  if (thread.joinable()) thread.join();
  return 0;
}
