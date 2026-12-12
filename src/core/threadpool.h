/* threadpool.h - minimaler Thread-Pool (SDL-Threads) fuer parallele Schleifen */
#ifndef TS_THREADPOOL_H
#define TS_THREADPOOL_H

typedef struct ts_pool ts_pool;
typedef void (*ts_pool_fn)(void *ctx, int job, int worker);

/* nthreads = Gesamtzahl der Threads inkl. aufrufendem; 0 = Anzahl CPU-Kerne */
ts_pool *ts_pool_create(int nthreads);
void ts_pool_destroy(ts_pool *p);
int ts_pool_size(const ts_pool *p);          /* Anzahl Threads inkl. Aufrufer (>= 1) */
int ts_pool_auto_threads(void);              /* erkannte Kerne (1..16) */
/* Fuehrt fn(ctx, job, worker) fuer job = 0..njobs-1 aus; kehrt zurueck, wenn alle fertig sind.
 * worker in [0, ts_pool_size()). Muss immer vom selben Thread aufgerufen werden. */
void ts_pool_run(ts_pool *p, int njobs, ts_pool_fn fn, void *ctx);

#endif
