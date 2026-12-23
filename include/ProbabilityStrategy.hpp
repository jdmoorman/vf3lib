#ifndef PROBABILITY_STRATEGY_HPP
#define PROBABILITY_STRATEGY_HPP

#include <cmath>
#include <cstdint>
#include <map>
#include <type_traits>
#include <utility>
#include <vector>
#include <ARGraph.hpp>

namespace vflib
{
	template <typename Node, typename Edge>
	class NodeProbabilityStrategy
	{
	protected:
		std::vector<double> degree;
		std::vector<double> out_deg;
		std::vector<double> in_deg;
		std::map<Node, double> labels;
		std::map<Edge, double> edge_labels;

		void EvaluateProbabilities(ARGraph<Node, Edge>* source)
		{
			if (!source || source->NodeCount() == 0)
				return;

			const uint32_t node_count = source->NodeCount();
			const uint32_t out_deg_size = source->OutMaxDegree() + 1;
			const uint32_t in_deg_size = source->InMaxDegree() + 1;
			const uint32_t degree_size = source->MaxDegree() + 1;

			std::vector<uint32_t> out_cnt(out_deg_size, 0);
			std::vector<uint32_t> in_cnt(in_deg_size, 0);
			std::vector<uint32_t> tot_cnt(degree_size, 0);
			std::map<Node, uint32_t> labelsmap;

			for (uint32_t i = 0; i < node_count; ++i)
			{
				uint32_t od = source->OutEdgeCount(i);
				uint32_t id = source->InEdgeCount(i);
				out_cnt[od]++;
				in_cnt[id]++;
				tot_cnt[od + id]++;
				labelsmap[source->GetNodeAttr(i)]++;
			}

			const double inv_n = 1.0 / static_cast<double>(node_count);
			out_deg.resize(out_deg_size);
			for (uint32_t i = 0; i < out_deg_size; ++i) out_deg[i] = out_cnt[i] * inv_n;

			in_deg.resize(in_deg_size);
			for (uint32_t i = 0; i < in_deg_size; ++i) in_deg[i] = in_cnt[i] * inv_n;

			degree.resize(degree_size);
			for (uint32_t i = 0; i < degree_size; ++i) degree[i] = tot_cnt[i] * inv_n;

			for (const auto& kv : labelsmap)
				labels[kv.first] = kv.second * inv_n;

			if constexpr (!std::is_same_v<Edge, Empty>)
			{
				const auto& eattrs = source->GetOutEdgeAttrs();
				if (!eattrs.empty())
				{
					// Keep edge-label estimation sublinear O(sqrt(|E|)) with zero magic constants.
					const size_t total_e = eattrs.size();
					const size_t step = std::max<size_t>(1, static_cast<size_t>(std::sqrt(static_cast<double>(total_e))));
					size_t sampled = 0;

					std::vector<std::pair<Edge, uint32_t>> small_cnt;
					small_cnt.reserve(16);
					std::map<Edge, uint32_t> large_cnt;
					bool spilled = false;

					for (size_t idx = 0; idx < total_e; idx += step)
					{
						const Edge& e = eattrs[idx];
						sampled++;
						if (!spilled)
						{
							bool found = false;
							for (auto& kv : small_cnt)
							{
								if (kv.first == e)
								{
									kv.second++;
									found = true;
									break;
								}
							}
							if (!found)
							{
								if (small_cnt.size() < 16)
								{
									small_cnt.emplace_back(e, 1u);
								}
								else
								{
									for (const auto& kv : small_cnt)
										large_cnt[kv.first] = kv.second;
									small_cnt.clear();
									large_cnt[e]++;
									spilled = true;
								}
							}
						}
						else
						{
							large_cnt[e]++;
						}
					}

					const double inv_e = 1.0 / static_cast<double>(sampled);
					if (!spilled)
					{
						for (const auto& kv : small_cnt)
							edge_labels[kv.first] = kv.second * inv_e;
					}
					else
					{
						for (const auto& kv : large_cnt)
							edge_labels[kv.first] = kv.second * inv_e;
					}
				}
			}
		}

		double EdgeLabelFactor(ARGraph<Node, Edge>* g, nodeID_t id) const
		{
			if constexpr (std::is_same_v<Edge, Empty>)
			{
				(void)g;
				(void)id;
				return 1.0;
			}
			else
			{
				if (edge_labels.empty())
					return (g->EdgeCount(id) == 0) ? 1.0 : 0.0;
				double factor = 1.0;
				const uint32_t od = g->OutEdgeCount(id);
				const Edge* oattrs = g->GetOutEdgeAttrSet(id);
				for (uint32_t i = 0; i < od; ++i)
				{
					auto it = edge_labels.find(oattrs[i]);
					if (it == edge_labels.end()) return 0.0;
					factor *= it->second;
				}
				const uint32_t ind = g->InEdgeCount(id);
				const Edge* iattrs = g->GetInEdgeAttrSet(id);
				for (uint32_t i = 0; i < ind; ++i)
				{
					auto it = edge_labels.find(iattrs[i]);
					if (it == edge_labels.end()) return 0.0;
					factor *= it->second;
				}
				return factor;
			}
		}

	public:
		explicit NodeProbabilityStrategy(ARGraph<Node, Edge>* g2) { EvaluateProbabilities(g2); }
		virtual ~NodeProbabilityStrategy() = default;
		virtual double GetProbability(ARGraph<Node, Edge>* g1, nodeID_t id) = 0;
	};

	template <typename Node, typename Edge>
	class UniformProbability
	{
	public:
		explicit UniformProbability(ARGraph<Node, Edge>*) {}
		double GetProbability(ARGraph<Node, Edge>* g, nodeID_t) const
		{
			return g->NodeCount() > 0 ? (1.0 / g->NodeCount()) : 0.0;
		}
	};

	template <typename Node, typename Edge>
	class IsoNodeProbability : public NodeProbabilityStrategy<Node, Edge>
	{
	public:
		explicit IsoNodeProbability(ARGraph<Node, Edge>* source)
			: NodeProbabilityStrategy<Node, Edge>(source) {}

		double GetProbability(ARGraph<Node, Edge>* g, nodeID_t id) override
		{
			uint32_t od = g->OutEdgeCount(id);
			uint32_t ind = g->InEdgeCount(id);
			uint32_t deg = od + ind;
			if (od >= this->out_deg.size() || ind >= this->in_deg.size() || deg >= this->degree.size())
				return 0.0;
			auto it = this->labels.find(g->GetNodeAttr(id));
			double label_p = (it != this->labels.end()) ? it->second : 0.0;
			return this->out_deg[od] * this->in_deg[ind] * this->degree[deg] * label_p
				* this->EdgeLabelFactor(g, id);
		}
	};

	template <typename Node, typename Edge>
	class SubIsoNodeProbability : public NodeProbabilityStrategy<Node, Edge>
	{
	public:
		explicit SubIsoNodeProbability(ARGraph<Node, Edge>* source)
			: NodeProbabilityStrategy<Node, Edge>(source) {}

		double GetProbability(ARGraph<Node, Edge>* g, nodeID_t id) override
		{
			uint32_t od = g->OutEdgeCount(id);
			uint32_t ind = g->InEdgeCount(id);
			uint32_t deg = od + ind;

			double out_p = 0.0, in_p = 0.0, tot_p = 0.0;
			for (uint32_t i = od; i < this->out_deg.size(); ++i) out_p += this->out_deg[i];
			for (uint32_t i = ind; i < this->in_deg.size(); ++i) in_p += this->in_deg[i];
			for (uint32_t i = deg; i < this->degree.size(); ++i) tot_p += this->degree[i];

			auto it = this->labels.find(g->GetNodeAttr(id));
			double label_p = (it != this->labels.end()) ? it->second : 0.0;
			return out_p * in_p * tot_p * label_p * this->EdgeLabelFactor(g, id);
		}
	};
}

#endif
