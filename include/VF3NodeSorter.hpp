#ifndef VF3NODE_SORTER_HPP
#define VF3NODE_SORTER_HPP

#include <algorithm>
#include <cstdint>
#include <vector>

#include <ARGraph.hpp>
#include <ProbabilityStrategy.hpp>

namespace vflib
{
	struct VF3SortingNode
	{
		nodeID_t id;
		uint32_t deg;
		double probability;
		uint32_t degM = 0;
		bool used = false;
		bool inCandidate = false;

		VF3SortingNode(nodeID_t id, uint32_t deg, double probability)
			: id(id), deg(deg), probability(probability) {}

		bool operator<(const VF3SortingNode& rhs) const
		{
			if (degM != rhs.degM) return degM > rhs.degM;
			if (probability != rhs.probability) return probability < rhs.probability;
			return deg > rhs.deg;
		}
	};

	template <typename Node, typename Edge,
		typename Probability = UniformProbability<Node, Edge>>
	class VF3NodeSorter
	{
	private:
		Probability probability;

		static void AddNodeToSortedSet(ARGraph<Node, Edge>* pattern, nodeID_t node,
			std::vector<VF3SortingNode>& nodes, std::vector<nodeID_t>& candidates,
			std::vector<nodeID_t>& nodes_order)
		{
			nodes_order.push_back(node);
			nodes[node].used = true;
			nodes[node].inCandidate = true;
			nodes[node].degM = 0;

			const uint32_t in_cnt = pattern->InEdgeCount(node);
			for (uint32_t i = 0; i < in_cnt; ++i)
			{
				nodeID_t neigh = pattern->GetInEdge(node, i);
				if (!nodes[neigh].used) nodes[neigh].degM++;
				if (!nodes[neigh].inCandidate)
				{
					nodes[neigh].inCandidate = true;
					candidates.push_back(neigh);
				}
			}

			const uint32_t out_cnt = pattern->OutEdgeCount(node);
			for (uint32_t i = 0; i < out_cnt; ++i)
			{
				nodeID_t neigh = pattern->GetOutEdge(node, i);
				if (!nodes[neigh].used) nodes[neigh].degM++;
				if (!nodes[neigh].inCandidate)
				{
					nodes[neigh].inCandidate = true;
					candidates.push_back(neigh);
				}
			}
		}

	public:
		explicit VF3NodeSorter(ARGraph<Node, Edge>* target) : probability(target) {}

		std::vector<nodeID_t> SortNodes(ARGraph<Node, Edge>* pattern)
		{
			return SortNodesImpl(pattern, NULL_NODE, nullptr);
		}

		std::vector<nodeID_t> SortNodesStartingAt(ARGraph<Node, Edge>* pattern, nodeID_t root)
		{
			return SortNodesImpl(pattern, root, nullptr);
		}

		std::vector<nodeID_t> SortNodesWithPrefix(ARGraph<Node, Edge>* pattern,
			const std::vector<uint8_t>& in_prefix)
		{
			return SortNodesImpl(pattern, NULL_NODE, &in_prefix);
		}

	private:
		std::vector<nodeID_t> SortNodesImpl(ARGraph<Node, Edge>* pattern,
			nodeID_t forced_root, const std::vector<uint8_t>* in_prefix)
		{
			const uint32_t nodeCount = pattern->NodeCount();
			std::vector<nodeID_t> nodes_order;
			if (nodeCount == 0) return nodes_order;
			nodes_order.reserve(nodeCount);

			std::vector<VF3SortingNode> nodes;
			nodes.reserve(nodeCount);
			for (uint32_t i = 0; i < nodeCount; ++i)
				nodes.emplace_back(i, pattern->EdgeCount(i), probability.GetProbability(pattern, i));

			std::vector<nodeID_t> candidates;
			candidates.reserve(nodeCount);

			auto pick_best = [&](bool prefix_only) -> nodeID_t {
				nodeID_t best = NULL_NODE;
				for (nodeID_t id : candidates)
				{
					if (nodes[id].used) continue;
					if (prefix_only && !(*in_prefix)[id]) continue;
					if (best == NULL_NODE || nodes[id] < nodes[best])
						best = id;
				}
				if (best != NULL_NODE) return best;
				for (uint32_t i = 0; i < nodeCount; ++i)
				{
					if (nodes[i].used) continue;
					if (prefix_only && !(*in_prefix)[i]) continue;
					if (best == NULL_NODE ||
						nodes[i].probability < nodes[best].probability ||
						(nodes[i].probability == nodes[best].probability && nodes[i].deg > nodes[best].deg))
					{
						best = i;
					}
				}
				return best;
			};

			uint32_t prefix_count = 0;
			if (in_prefix)
			{
				for (uint32_t i = 0; i < nodeCount; ++i)
					if ((*in_prefix)[i]) prefix_count++;
			}

			nodeID_t root = forced_root;
			if (root == NULL_NODE)
				root = pick_best(in_prefix && prefix_count > 0);
			AddNodeToSortedSet(pattern, root, nodes, candidates, nodes_order);

			for (uint32_t n = 1; n < nodeCount; ++n)
			{
				bool prefix_only = (in_prefix != nullptr && n < prefix_count);
				nodeID_t next = pick_best(prefix_only);
				if (next != NULL_NODE)
					AddNodeToSortedSet(pattern, next, nodes, candidates, nodes_order);
			}

			return nodes_order;
		}
	};
}

#endif
