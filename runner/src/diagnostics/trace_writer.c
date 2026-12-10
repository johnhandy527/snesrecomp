#include "diagnostics/trace_writer.h"
#if defined(SNESRECOMP_IOS_NATIVE_HOST)
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#include <time.h>
#include <stdint.h>
#else
#include "desktop/sdl_compat.h"
#endif
#include <recomp_diagnostics/trace_writer.h>

/* Row formatting and simulation-thread observations stay in the engine. */
static uint32_t trace_ticks(void *unused) {
  (void)unused;
#if defined(SNESRECOMP_IOS_NATIVE_HOST)
  struct timespec now;
  if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) return 0;
  return (uint32_t)((uint64_t)now.tv_sec * 1000u + (uint64_t)now.tv_nsec / 1000000u);
#else
  return (uint32_t)SDL_GetTicks();
#endif
}
static void trace_sleep(void *unused, unsigned milliseconds) {
  (void)unused;
#if defined(SNESRECOMP_IOS_NATIVE_HOST)
  struct timespec request = { (time_t)(milliseconds / 1000u), (long)(milliseconds % 1000u) * 1000000L };
  while (nanosleep(&request, &request) != 0) {}
#else
  SDL_Delay(milliseconds);
#endif
}
#ifdef SNES_TRACE_WRITER_TEST
static void trace_ready(void *unused) {
  extern void SnesTraceWriterTestGate(void);
  (void)unused;
  SnesTraceWriterTestGate();
}
#endif
SnesTraceWriter *SnesTraceWriterOpen(const char *stem, const char *header,
                                    size_t segment_bytes, unsigned keep) {
  RecompTraceOptions options = recomp_trace_options(segment_bytes, keep);
  options.host.ticks_ms = trace_ticks;
  options.host.sleep_ms = trace_sleep;
#ifdef SNES_TRACE_WRITER_TEST
  options.host.worker_ready = trace_ready;
#endif
  return (SnesTraceWriter *)recomp_trace_open(stem, header, &options);
}
bool SnesTraceWriterWrite(SnesTraceWriter *writer, const char *row, size_t size) {
  return recomp_trace_write((RecompTraceWriter *)writer, row, size) != 0;
}
const char *SnesTraceWriterError(SnesTraceWriter *writer) {
  return recomp_trace_error((RecompTraceWriter *)writer);
}
const char *SnesTraceWriterClose(SnesTraceWriter *writer) {
  return recomp_trace_close((RecompTraceWriter *)writer);
}
