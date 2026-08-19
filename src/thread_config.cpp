#include <stairs/thread_config.h>

#include <cstdlib>
#include <thread>

int g_num_threads = 1;

void init_thread_config()
{
    g_num_threads = 1;

    int n = 0;
    const char* env = std::getenv("STAIR_THREADS");
    if (env)
        n = std::atoi(env);

    if (n <= 0)
        n = static_cast<int>(std::thread::hardware_concurrency());

    if (n <= 0)
        n = 1;

    g_num_threads = n;
}
