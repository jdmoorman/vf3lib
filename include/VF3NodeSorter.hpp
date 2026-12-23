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

			auto best_root = std::min_element(nodes.begin(), nodes.end(),
				[](const VF3SortingNode& a, const VF3SortingNode& b) {
					if (a.probability != b.probability) return a.probability < b.probability;
					return a.deg > b.deg;
				});
			AddNodeToSortedSet(pattern, best_root->id, nodes, candidates, nodes_order);

			for (uint32_t n = 0; n < nodeCount - 1; ++n)
			{
				auto cand_it = std::min_element(candidates.begin(), candidates.end(),
					[&](nodeID_t a, nodeID_t b) { return nodes[a] < nodes[b]; });

				if (cand_it == candidates.end() || nodes[*cand_it].used)
				{
					auto unused_it = std::find_if(nodes.begin(), nodes.end(),
						[](const VF3SortingNode& s) { return !s.used; });
					if (unused_it != nodes.end())
						AddNodeToSortedSet(pattern, unused_it->id, nodes, candidates, nodes_order);
				}
				else
				{
					AddNodeToSortedSet(pattern, *cand_it, nodes, candidates, nodes_order);
				}
			}

			return nodes_order;
		}
	};
}

#endif
