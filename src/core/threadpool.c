#include <stdlib.h>
#include <SDL.h>
#include "core/threadpool.h"

struct ts_pool {
  int nworkers;                 /* zusaetzliche Threads (ohne Aufrufer) */
  SDL_Thread **threads;
  SDL_sem *start, *done;
  SDL_atomic_t next;
  volatile int quit;
  int njobs;
  ts_pool_fn fn;
  void *ctx;
};

typedef struct { ts_pool *p; int id; } worker_arg;

static void work_loop(ts_pool *p, int worker) {
  for (;;) {
    int j = SDL_AtomicAdd(&p->next, 1);
    if (j >= p->njobs) break;
    p->fn(p->ctx, j, worker);
  }
}

static int worker_main(void *arg) {
  worker_arg *wa = (worker_arg *)arg;
  ts_pool *p = wa->p; int id = wa->id;
  free(wa);
  for (;;) {
    SDL_SemWait(p->start);
    if (p->quit) break;
    work_loop(p, id);
    SDL_SemPost(p->done);
  }
  return 0;
}

int ts_pool_auto_threads(void) {
  int n = SDL_GetCPUCount();
  return n < 1 ? 1 : (n > 16 ? 16 : n);
}

ts_pool *ts_pool_create(int nthreads) {
  if (nthreads <= 0) nthreads = ts_pool_auto_threads();
  if (nthreads > 32) nthreads = 32;
  ts_pool *p = calloc(1, sizeof *p);
  if (!p) return NULL;
  p->nworkers = nthreads - 1;
  p->start = SDL_CreateSemaphore(0);
  p->done = SDL_CreateSemaphore(0);
  if (p->nworkers > 0) p->threads = calloc((size_t)p->nworkers, sizeof(SDL_Thread *));
  int ok = 0;
  for (int i = 0; i < p->nworkers; i++) {
    worker_arg *wa = malloc(sizeof *wa); wa->p = p; wa->id = i + 1;
    p->threads[i] = SDL_CreateThread(worker_main, "raster", wa);
    if (!p->threads[i]) { free(wa); break; }
    ok++;
  }
  if (ok < p->nworkers) {            /* Thread-Erzeugung fehlgeschlagen -> mit weniger Threads weiter */
    p->nworkers = ok;
  }
  return p;
}

void ts_pool_destroy(ts_pool *p) {
  if (!p) return;
  p->quit = 1;
  for (int i = 0; i < p->nworkers; i++) SDL_SemPost(p->start);
  for (int i = 0; i < p->nworkers; i++) SDL_WaitThread(p->threads[i], NULL);
  free(p->threads);
  SDL_DestroySemaphore(p->start); SDL_DestroySemaphore(p->done);
  free(p);
}

int ts_pool_size(const ts_pool *p) { return p ? p->nworkers + 1 : 1; }

void ts_pool_run(ts_pool *p, int njobs, ts_pool_fn fn, void *ctx) {
  if (njobs <= 0) return;
  if (!p || p->nworkers == 0 || njobs == 1) {
    for (int j = 0; j < njobs; j++) fn(ctx, j, 0);
    return;
  }
  p->fn = fn; p->ctx = ctx; p->njobs = njobs;
  SDL_AtomicSet(&p->next, 0);
  int wake = p->nworkers < njobs - 1 ? p->nworkers : njobs - 1;
  /* nicht geweckte Worker bleiben schlafen; wir warten nur auf die geweckten */
  for (int i = 0; i < wake; i++) SDL_SemPost(p->start);
  work_loop(p, 0);
  for (int i = 0; i < wake; i++) SDL_SemWait(p->done);
}
