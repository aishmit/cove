#pragma once
#include <vector>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <functional>

class ThreadPool
{
public:
    explicit ThreadPool(unsigned int threads);
    ~ThreadPool();
    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    void parallelize(unsigned int rows, unsigned int batch, const std::function<void(unsigned int, unsigned int)>& job);

private:
    void workerLoop();
    void runBatch();

    std::vector<std::thread> m_workers;
    std::mutex m_mutex;
    std::condition_variable m_wake;
    std::condition_variable m_done;
    const std::function<void(unsigned int, unsigned int)>* m_job = nullptr;
    unsigned int m_rows = 0, m_batch = 0;
    std::atomic<unsigned int> m_next{0};   
    unsigned int m_generation = 0;         
    unsigned int m_busy = 0;               
    bool m_stop = false;
};
