#ifndef PARALLELMATCHINGTHREADPOOLWLS_HPP
#define PARALLELMATCHINGTHREADPOOLWLS_HPP

#include <cstdint>
#include <vector>

#include "ARGraph.hpp"
#include "ParallelMatchingEngine.hpp"

namespace vflib {

template <typename VFState>
class ParallelMatchingEngineWLS : public ParallelMatchingEngine<VFState>
{
private:
	uint16_t ssrLimitLevelForGlobalStack;
	uint16_t localStackLimitSize;
	std::vector<std::vector<VFState*>> localStateStack;

	void PreMatching(VFState* s) override
	{
		if (!localStackLimitSize)
			localStackLimitSize = static_cast<uint16_t>(s->GetGraph1()->NodeCount());
	}

	void PutState(VFState* s, ThreadId thread_id) override
	{
		if (thread_id == NULL_THREAD ||
			s->CoreLen() <= ssrLimitLevelForGlobalStack ||
			localStateStack[thread_id].size() > localStackLimitSize)
		{
			ParallelMatchingEngine<VFState>::PutState(s, thread_id);
		}
		else
		{
			localStateStack[thread_id].push_back(s);
		}
	}

	void GetState(VFState** res, ThreadId thread_id) override
	{
		if (!localStateStack[thread_id].empty())
		{
			*res = localStateStack[thread_id].back();
			localStateStack[thread_id].pop_back();
		}
		else
		{
			ParallelMatchingEngine<VFState>::GetState(res, thread_id);
		}
	}

public:
	ParallelMatchingEngineWLS(unsigned short int numThreads,
		bool storeSolutions = false,
		short int cpu = -1,
		uint16_t ssrLimitLevelForGlobalStack = 3,
		uint16_t localStackLimitSize = 0,
		MatchingVisitor<VFState>* visit = nullptr)
		: ParallelMatchingEngine<VFState>(numThreads, storeSolutions, cpu, visit),
		  ssrLimitLevelForGlobalStack(ssrLimitLevelForGlobalStack),
		  localStackLimitSize(localStackLimitSize),
		  localStateStack(numThreads)
	{}

	~ParallelMatchingEngineWLS() override = default;
};

} // namespace vflib

#endif
