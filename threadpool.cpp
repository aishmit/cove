#include "threadpool.h"

ThreadPool::ThreadPool(unsigned int threads)
: m_workers(std::max(1u, threads) - 1)
{
    for (auto& worker : m_workers)
    {
        worker = std::thread(&ThreadPool::workerLoop, this);
    }
}

ThreadPool::~ThreadPool()
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_stop = true;
    }
    m_wake.notify_all();
    for (auto& worker : m_workers)
    {
        worker.join();
    }
}

void ThreadPool::workerLoop()
{
    unsigned int generation = 0;
    while (true)
    {
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_wake.wait(lock, [this, generation] { return m_stop || m_generation != generation; });
            if (m_stop) break;
            generation = m_generation;
        }
        runBatch();
        {
            std::lock_guard lock(m_mutex);
            if (--m_busy == 0)
                m_done.notify_one();
        }
    }
}

void ThreadPool::parallelize(unsigned int rows, unsigned int batch, const std::function<void(unsigned int, unsigned int)>& job)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_job = &job;
        m_rows = rows;
        m_batch = batch;
        m_next = 0;
        m_busy = m_workers.size();
        m_generation += 1;
    }
    m_wake.notify_all();
    runBatch();
    std::unique_lock lock(m_mutex);
    m_done.wait(lock, [this] { return m_busy == 0; });
}

void ThreadPool::runBatch()
{
    const unsigned int batchCount = (m_rows + m_batch - 1) / m_batch;
    while (true)
    {
        const unsigned int i = m_next.fetch_add(1);
        if (i >= batchCount)
            return;
        
            const unsigned int first = i * m_batch + 1;
            const unsigned int last = std::min(m_rows, (i + 1) * m_batch);

            (*m_job)(first, last);
    }
}