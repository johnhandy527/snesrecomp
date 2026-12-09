#include "ios_host.h"
#include "common_rtl.h"
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
int snesrecomp_ios_host_start(SnesIOSHostState *s, const SnesIOSHostGame *g) {
  if (!s || !g || !g->display_name || !g->callbacks.run_frame) return -1;
  memset(s, 0, sizeof(*s)); s->game = g; s->running = s->active = 1;
  if (g->callbacks.start && g->callbacks.start(g->context) != 0) {
    if (g->callbacks.stop) g->callbacks.stop(g->context);
    s->running = 0;
    return -1;
  }
  s->started = 1;
  if (g->callbacks.set_active) g->callbacks.set_active(g->context, 1);
  return 0;
}
void snesrecomp_ios_host_set_active(SnesIOSHostState *s, int active) {
  if (!s || !s->started || !s->running) return;
  active = active != 0; if (s->active == active) return;
  s->active = active;
  if (s->game->callbacks.set_active) s->game->callbacks.set_active(s->game->context, active);
}
int snesrecomp_ios_host_iterate(SnesIOSHostState *s) {
  if (!s || !s->started || !s->running) return 0;
  if (s->active) {
    uint32_t p1 = s->touch[0] | s->controller[0];
    uint32_t p2 = s->touch[1] | s->controller[1];
    int result = s->game->callbacks.run_frame(s->game->context, p1, p2);
    if (result < SNES_IOS_FRAME_STALLED) { s->running = 0; return 0; }
    if (result == SNES_IOS_FRAME_ADVANCED) ++s->simulation_frames;
  }
  if (s->game->callbacks.present) s->game->callbacks.present(s->game->context);
  return s->running;
}
void snesrecomp_ios_host_set_touch(SnesIOSHostState *s, int p, uint32_t b) {
  if (s && p >= 0 && p < 2) s->touch[p] = b;
}
void snesrecomp_ios_host_set_controller(SnesIOSHostState *s, int p, uint32_t b) {
  if (s && p >= 0 && p < 2) s->controller[p] = b;
}
void snesrecomp_ios_host_stop(SnesIOSHostState *s) {
  if (!s || !s->started) return;
  s->running = 0;
  if (s->game->callbacks.stop) s->game->callbacks.stop(s->game->context);
  s->started = s->active = 0;
}


/* The desktop host supplies these primitives from host_main.c. Native iOS
 * supplies equivalent host services without importing SDL. */
static pthread_mutex_t s_ios_apu_mutex;
static pthread_once_t s_ios_apu_mutex_once = PTHREAD_ONCE_INIT;
static _Thread_local unsigned s_ios_apu_lock_depth;

static void ios_apu_mutex_init(void) {
  pthread_mutexattr_t attributes;
  if (pthread_mutexattr_init(&attributes) != 0) abort();
  (void)pthread_mutexattr_settype(&attributes, PTHREAD_MUTEX_RECURSIVE);
  if (pthread_mutex_init(&s_ios_apu_mutex, &attributes) != 0) abort();
  (void)pthread_mutexattr_destroy(&attributes);
}

void RtlApuLock(void) {
  (void)pthread_once(&s_ios_apu_mutex_once, ios_apu_mutex_init);
  if (pthread_mutex_lock(&s_ios_apu_mutex) != 0) {
    fprintf(stderr, "Error: APU mutex lock failed\\n");
    abort();
  }
  ++s_ios_apu_lock_depth;
}

void RtlApuUnlock(void) {
  if (s_ios_apu_lock_depth == 0) {
    fprintf(stderr, "Error: unbalanced APU mutex unlock\\n");
    abort();
  }
  --s_ios_apu_lock_depth;
  if (pthread_mutex_unlock(&s_ios_apu_mutex) != 0) {
    fprintf(stderr, "Error: APU mutex unlock failed\\n");
    abort();
  }
  if (s_ios_apu_lock_depth == 0) RtlAudioWaitForConsumer();
}

/* The AVAudioSourceNode pulls PCM on demand. The desktop producer-wait
 * callback is not installed by this host, so this hook is intentionally a
 * no-op until a native back-pressure callback is registered. */
void RtlAudioWaitForConsumer(void) {}

void Die(const char *error) __attribute__((noreturn));
void Die(const char *error) {
  fprintf(stderr, "Error: %s\\n", error ? error : "Unknown native iOS host failure");
  abort();
}

void MkDir(const char *path) {
  if (!path || !*path) return;
  if (mkdir(path, 0755) != 0 && errno != EEXIST)
    fprintf(stderr, "Warning: unable to create directory '%s': %s\\n",
            path, strerror(errno));
}
