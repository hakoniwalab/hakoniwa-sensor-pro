#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace hakoniwa::mujoco_sensors {

/**
 * @brief Fork-join pool for ray batches: run(count, chunk, job) calls job(begin, end) on
 *        consecutive ranges that together cover [0, count) exactly once, on the pool's
 *        threads and the calling thread, and returns when all are done.
 *
 * Ranges are taken one chunk at a time, so slower cores take fewer of them. run() calls
 * from several threads are served one after the other. The job must not call run().
 */
class RayCastThreadPool {
public:
    /// threads: workers besides the calling thread (0: run() works on the calling thread only).
    explicit RayCastThreadPool(unsigned threads);
    ~RayCastThreadPool();
    RayCastThreadPool(const RayCastThreadPool&) = delete;
    RayCastThreadPool& operator=(const RayCastThreadPool&) = delete;

    /// Workers plus the calling thread.
    unsigned concurrency() const { return static_cast<unsigned>(workers_.size()) + 1; }

    void run(std::size_t count, std::size_t chunk, const std::function<void(std::size_t, std::size_t)>& job);

    /// Workers (total - 1, at least 0) for a pool of `requested` threads in all, the caller
    /// included. HAKO_RAY_CAST_THREADS (1..256), when set, overrides it; `requested` 0 means
    /// the hardware concurrency. Values above 256 are taken as 256.
    static unsigned workers_for(unsigned requested);
    /// workers_for(0).
    static unsigned default_workers() { return workers_for(0); }

private:
    void work_loop();
    void take_ranges();

    std::vector<std::thread> workers_;
    std::mutex run_mutex_;  // one run() at a time
    std::mutex mutex_;
    std::condition_variable start_;
    std::condition_variable done_;
    std::size_t generation_{0};
    bool stop_{false};
    unsigned busy_{0};
    // The current run.
    const std::function<void(std::size_t, std::size_t)>* job_{nullptr};
    std::size_t count_{0};
    std::size_t chunk_{1};
    std::atomic<std::size_t> next_{0};
};

}  // namespace hakoniwa::mujoco_sensors
