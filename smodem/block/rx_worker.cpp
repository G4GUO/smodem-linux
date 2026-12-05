// rx_worker.cpp : see rx_worker.h.
#include "stdafx.h"
#include <stdio.h>
#include "rx_worker.h"

// Bind the worker to the block service it will decode with.
RxWorker::RxWorker(BlockModem &modem) : m_modem(modem) {}

RxWorker::~RxWorker()
{
	stop();
}

// Start the worker thread that runs receive_block() continuously.
void RxWorker::start()
{
	if (m_run.exchange(true)) return;
	m_thread = std::thread(&RxWorker::run, this);
}

// Stop and join the worker, discarding what is queued.
void RxWorker::stop()
{
	if (!m_run.exchange(false)) return;
	m_cv.notify_all();
	if (m_thread.joinable()) m_thread.join();
}

// Blocks waiting for the consumer.
size_t RxWorker::queued()
{
	std::lock_guard<std::mutex> lk(m_mu);
	return m_queue.size();
}

// Worker thread body: decode continuously and queue whole blocks, bounded by the queue cap.
void RxWorker::run()
{
	while (m_run.load()) {
		std::optional<RxBlock> b = m_modem.receive_block(std::chrono::milliseconds(200));
		if (!b) continue;
		{
			std::lock_guard<std::mutex> lk(m_mu);
			if (m_queue.size() >= m_max) {
				// A consumer that cannot keep up loses the next block; say so rather than
				// growing the queue without limit.
				m_dropped.fetch_add(1);
				m_cv.notify_one();
				continue;
			}
			m_queue.push_back(std::move(*b));
		}
		m_decoded.fetch_add(1);
		m_cv.notify_one();
	}
}

// Take one queued block, waiting up to the timeout; false when none arrived.
bool RxWorker::pop(RxBlock &out, std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lk(m_mu);
	if (!m_cv.wait_for(lk, timeout, [&] { return !m_queue.empty() || !m_run.load(); }))
		return false;
	if (m_queue.empty()) return false;    // stopped with nothing left
	out = std::move(m_queue.front());
	m_queue.pop_front();
	return true;
}
