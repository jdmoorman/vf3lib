#ifndef PARALLELMATCHINGTHREADPOOL_HPP
#define PARALLELMATCHINGTHREADPOOL_HPP

#include <atomic>
#include <cstdint>
#include <iostream>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
#include <pthread.h>
#include <sched.h>
#endif

#include "ARGraph.hpp"
#include "MatchingEngine.hpp"

namespace vflib {

using ThreadId = unsigned short;
constexpr ThreadId NULL_THREAD = (std::numeric_limits<ThreadId>::max)();

template <typename VFState>
class ParallelMatchingEngine : public MatchingEngine<VFState>
{
protected:
	using MatchingEngine<VFState>::solutions;
	using MatchingEngine<VFState>::visit;
	using MatchingEngine<VFState>::solCount;
	using MatchingEngine<VFState>::storeSolutions;
	using MatchingEngine<VFState>::first_solution_time;

	std::atomic<bool> once;
	int16_t cpu;
	int16_t numThreads;
	uint32_t targetNodeCount = 0;
	std::vector<std::thread> pool;
	std::atomic<int32_t> statesToBeExplored;

	std::mutex stackMutex;
	std::vector<VFState*> globalStateStack;
	std::mutex solutionMutex;

	virtual void PreMatching(VFState*) {}

	virtual void PutState(VFState* s, ThreadId)
	{
		std::lock_guard<std::mutex> lock(stackMutex);
		globalStateStack.push_back(s);
	}

	virtual void GetState(VFState** res, ThreadId)
	{
		std::lock_guard<std::mutex> lock(stackMutex);
		if (!globalStateStack.empty())
		{
			*res = globalStateStack.back();
			globalStateStack.pop_back();
		}
		else
		{
			*res = nullptr;
		}
	}

	void Run(ThreadId thread_id)
	{
		std::vector<uint64_t> tl_used_2((targetNodeCount + 63u) >> 6, 0);
		VFState* s = nullptr;
		while (statesToBeExplored.load(std::memory_order_acquire) > 0)
		{
			GetState(&s, thread_id);
			if (s)
			{
				s->BindUsed2(tl_used_2.data());
				ProcessState(s, thread_id);
				s->UnbindUsed2();
				statesToBeExplored.fetch_sub(1, std::memory_order_release);
				delete s;
			}
			else
			{
				std::this_thread::yield();
			}
		}
	}

	bool ProcessState(VFState* s, ThreadId thread_id)
	{
		if (s->IsGoal())
		{
			if (!once.exchange(true))
				first_solution_time = Clock::now();

			solCount.fetch_add(1, std::memory_order_relaxed);
			if (storeSolutions || visit)
			{
				std::lock_guard<std::mutex> lock(solutionMutex);
				if (storeSolutions)
				{
					MatchingSolution sol;
					s->GetCoreSet(sol);
					solutions.push_back(std::move(sol));
				}
				if (visit)
					return (*visit)(*s);
			}
			return true;
		}

		if (s->IsDead())
			return false;

		nodeID_t n1 = NULL_NODE, n2 = NULL_NODE;
		while (s->NextPair(&n1, &n2, n1, n2))
		{
			if (s->IsFeasiblePair(n1, n2))
				ExploreState(s, n1, n2, thread_id);
		}
		return false;
	}

	virtual void ExploreState(VFState* s, nodeID_t n1, nodeID_t n2, ThreadId thread_id)
	{
		statesToBeExplored.fetch_add(1, std::memory_order_relaxed);
		VFState* s1 = new VFState(*s);
		s1->AddPair(n1, n2);
		PutState(s1, thread_id);
	}

#if defined(__linux__) && !defined(__EMSCRIPTEN__)
	void SetAffinity(int core, pthread_t handle)
	{
		cpu_set_t cpuset;
		CPU_ZERO(&cpuset);
		CPU_SET(core, &cpuset);
		int rc = pthread_setaffinity_np(handle, sizeof(cpu_set_t), &cpuset);
		if (rc != 0)
			std::cerr << "Error calling pthread_setaffinity_np: " << rc << "\n";
	}
#endif

public:
	ParallelMatchingEngine(unsigned short int numThreads,
		bool storeSolutions = false,
		short int cpu = -1,
		MatchingVisitor<VFState>* visit = nullptr)
		: MatchingEngine<VFState>(visit, storeSolutions),
		  once(false),
		  cpu(cpu),
		  numThreads(numThreads),
		  pool(numThreads),
		  statesToBeExplored(0)
	{}

	~ParallelMatchingEngine() override
	{
		for (VFState* s : globalStateStack) delete s;
	}

	bool FindAllMatchings(VFState& s) override
	{
		targetNodeCount = s.GetGraph2()->NodeCount();
		statesToBeExplored.fetch_add(1, std::memory_order_relaxed);
		PreMatching(&s);
		PutState(new VFState(s), NULL_THREAD);
		StartPool();
		JoinPool();
		return true;
	}

	inline size_t GetThreadCount() const { return pool.size(); }

	void ResetSolutionCounter() override
	{
		solCount = 0;
		solutions.clear();
		once = false;
	}

	void StartPool()
	{
		int current_cpu = cpu;
		for (size_t i = 0; i < static_cast<size_t>(numThreads); ++i)
		{
			pool[i] = std::thread([this, i] { this->Run(static_cast<ThreadId>(i)); });
#if defined(__linux__) && !defined(__EMSCRIPTEN__)
			if (current_cpu > -1)
			{
				SetAffinity(current_cpu, pool[i].native_handle());
				current_cpu++;
			}
#endif
		}
	}

	inline void JoinPool()
	{
		for (auto& th : pool)
		{
			if (th.joinable())
				th.join();
		}
	}
};

} // namespace vflib

#endif
