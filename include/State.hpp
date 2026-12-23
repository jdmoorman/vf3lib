#ifndef STATE_HPP
#define STATE_HPP

#include <cstdint>
#include <utility>
#include <vector>
#include <ARGraph.hpp>

namespace vflib
{
	enum nodeDir_t {
		NODE_DIR_NONE = 0,
		NODE_DIR_IN   = 1,
		NODE_DIR_OUT  = 2
	};

	class State
	{
	protected:
		bool edgeInduced;
		nodeID_t *order;

		uint32_t n1, n2;
		uint32_t core_len;
		uint32_t orig_core_len;
		nodeID_t added_node1;

		nodeID_t *core_1;
		nodeID_t *core_2;
		int64_t *share_count;

		virtual void BackTrack() = 0;

	public:
		State(uint32_t n1, uint32_t n2, nodeID_t *order, bool edgeInduced)
			: edgeInduced(edgeInduced),
			  order(order),
			  n1(n1),
			  n2(n2),
			  core_len(0),
			  orig_core_len(0),
			  added_node1(NULL_NODE),
			  core_1(new nodeID_t[n1]),
			  core_2(new nodeID_t[n2]),
			  share_count(new int64_t(1))
		{
			for (uint32_t i = 0; i < n1; ++i) core_1[i] = NULL_NODE;
			for (uint32_t i = 0; i < n2; ++i) core_2[i] = NULL_NODE;
		}

		State(const State& state)
			: edgeInduced(state.edgeInduced),
			  order(state.order),
			  n1(state.n1),
			  n2(state.n2),
			  core_len(state.core_len),
			  orig_core_len(state.core_len),
			  added_node1(NULL_NODE),
			  core_1(state.core_1),
			  core_2(state.core_2),
			  share_count(state.share_count)
		{
			++(*share_count);
		}

		virtual ~State()
		{
			if (*share_count == 0)
			{
				delete[] core_1;
				delete[] core_2;
				delete share_count;
			}
		}

		virtual bool NextPair(nodeID_t *pn1, nodeID_t *pn2,
			nodeID_t prev_n1 = NULL_NODE, nodeID_t prev_n2 = NULL_NODE) = 0;
		virtual bool IsFeasiblePair(nodeID_t n1, nodeID_t n2) = 0;
		virtual void AddPair(nodeID_t n1, nodeID_t n2) = 0;
		virtual bool IsGoal() const = 0;
		virtual bool IsDead() const = 0;

		inline uint32_t CoreLen() const { return core_len; }

		inline void GetCoreSet(std::vector<std::pair<nodeID_t, nodeID_t>>& core) const
		{
			core.resize(n1);
			for (uint32_t i = 0; i < n1; ++i)
			{
				if (core_1[i] != NULL_NODE)
					core[i] = std::pair<nodeID_t, nodeID_t>(i, core_1[i]);
			}
		}
	};
}

#endif
