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
	uint16_t effectiveGlobalLimit = 1;

	void PreMatching(VFState* s) override
	{
		const uint32_t n1 = s->GetGraph1()->NodeCount();
		if (!localStackLimitSize)
			localStackLimitSize = static_cast<uint16_t>(n1);
		// Keep at least depth 1 split when n1 > 1 (so workers share work),
		// and never push leaf-level states (depth == n1) onto the global stack.
		uint16_t max_split = (n1 > 1) ? static_cast<uint16_t>(n1 - 1) : 0;
		effectiveGlobalLimit = (ssrLimitLevelForGlobalStack < max_split)
			? ssrLimitLevelForGlobalStack
			: max_split;
	}

	void ExploreState(VFState* s, nodeID_t n1, nodeID_t n2, ThreadId thread_id) override
	{
		if (s->CoreLen() < effectiveGlobalLimit)
		{
			ParallelMatchingEngine<VFState>::ExploreState(s, n1, n2, thread_id);
			return;
		}

		// Local subtree: zero heap allocation, zero atomic queue ops, reuses thread-local used_2!
		auto saved = s->SaveCursor();
		s->PushPairInPlace(n1, n2);
		this->ProcessState(s, thread_id);
		s->PopPairInPlace(n1, n2);
		s->RestoreCursor(saved);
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
		  localStackLimitSize(localStackLimitSize)
	{}

	~ParallelMatchingEngineWLS() override = default;
};

} // namespace vflib

#endif
