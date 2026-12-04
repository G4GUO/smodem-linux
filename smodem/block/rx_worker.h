// rx_worker.h : a continuous receive worker over a BlockModem.
//
// Gate 5 of the streaming plan: one thread pulls the receive source through the block
// service and queues decoded blocks; the consumer pops them with a timeout.  The queue is
// bounded, and a full queue is reported rather than grown.
#ifndef RX_WORKER_H
#define RX_WORKER_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <chrono>
#include "block_modem.h"

class RxWorker {
public:
	explicit RxWorker(BlockModem &modem);
	~RxWorker();

	void start();
	void stop();

	// Wait up to timeout for a decoded block.  Returns false on timeout or stop.
	bool pop(RxBlock &out, std::chrono::milliseconds timeout);

	long decoded() const { return m_decoded; }
	long dropped() const { return m_dropped; }
	size_t queued();

private:
	void run();

	BlockModem &m_modem;
	std::thread m_thread;
	std::atomic<bool> m_run{false};
	std::atomic<long> m_decoded{0};
	std::atomic<long> m_dropped{0};

	mutable std::mutex m_mu;
	std::condition_variable m_cv;
	std::deque<RxBlock> m_queue;
	size_t m_max = 16;
};

#endif
