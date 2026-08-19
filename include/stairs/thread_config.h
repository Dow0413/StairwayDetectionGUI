#ifndef STAIR_THREAD_CONFIG_H
#define STAIR_THREAD_CONFIG_H

// Global OpenMP thread count used across the whole pipeline.
// Resolved from the STAIR_THREADS environment variable (defaults to
// hardware_concurrency(), minimum 1). Must be a positive integer before
// being passed to NormalEstimationOMP::setNumberOfThreads, whose
// num_threads(threads_) clause is invalid for 0.
extern int g_num_threads;

// Read STAIR_THREADS env var; fall back to hardware_concurrency(); min 1.
void init_thread_config();

#endif // STAIR_THREAD_CONFIG_H
