#ifndef PROBABILITY_STRATEGY_HPP
#define PROBABILITY_STRATEGY_HPP

#include <cstdint>
#include <map>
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
			return this->out_deg[od] * this->in_deg[ind] * this->degree[deg] * label_p;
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
			return out_p * in_p * tot_p * label_p;
		}
	};
}

#endif
