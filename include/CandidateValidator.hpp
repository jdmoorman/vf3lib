#ifndef CANDIDATE_VALIDATOR_HPP
#define CANDIDATE_VALIDATOR_HPP

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <type_traits>
#include <vector>

#include <ARGraph.hpp>
#include <FastCheck.hpp>
#include <MatchingEngine.hpp>
#include <NodeClassifier.hpp>
#include <ProbabilityStrategy.hpp>
#include <VF3LightSubState.hpp>
#include <VF3NodeSorter.hpp>

namespace vflib
{
	struct ValidationResult
	{
		// Exact MCSP: candidates[u] lists all world nodes v with f(u) = v in at least one match
		// (populated when signal_only == false).
		std::vector<std::vector<nodeID_t>> candidates;
		// Exact SNSP: sorted world nodes participating in at least one match.
		std::vector<nodeID_t> signal_nodes;
		size_t solver_calls = 0;
		bool timed_out = false;
	};

	/**
	 * Solves the Minimal Candidate Sets Problem (MCSP) or Signal Node Set Problem (SNSP)
	 * from Moorman et al. (IEEE TNSE 2021, Algorithm 8) using VF3LightSubState.
	 *
	 * Pre-filters pairs using node-level statistics (node class, in/out degrees, self-loop,
	 * and per-edge-label degrees when edges are attributed), then validates remaining pairs
	 * via local pinned-root VF3L first-solution queries that mark all |V1| pairs in each
	 * discovered match simultaneously.
	 */
	template <typename Node, typename Edge>
	ValidationResult ValidateCandidates(
		ARGraph<Node, Edge>* g1,
		ARGraph<Node, Edge>* g2,
		bool edge_induced = false,
		bool signal_only = false,
		double timeout_ms = 0.0)
	{
		ValidationResult res;
		const uint32_t n1 = g1 ? g1->NodeCount() : 0;
		const uint32_t n2 = g2 ? g2->NodeCount() : 0;
		if (!signal_only)
			res.candidates.resize(n1);
		if (n1 == 0 || n1 > n2)
			return res;

		FastCheck<Node, Node, Edge, Edge> fc(g1, g2);
		if (!fc.CheckSubgraphIsomorphism())
			return res;

		NodeClassifier<Node, Edge> targ_cls(g2);
		NodeClassifier<Node, Edge> patt_cls(g1, targ_cls);
		std::vector<uint32_t> class_1 = patt_cls.GetClasses();
		std::vector<uint32_t> class_2 = targ_cls.GetClasses();
		const uint32_t nclass = patt_cls.CountClasses();

		// Precompute pattern self-loops and per-edge-label degree requirements (uclasm stats_filter)
		std::vector<uint8_t> pat_has_sl(n1, 0);
		std::vector<Edge> pat_sl_attr(n1);
		for (uint32_t u = 0; u < n1; ++u)
		{
			Edge ea{};
			if (g1->HasEdge(u, u, ea))
			{
				pat_has_sl[u] = 1;
				pat_sl_attr[u] = ea;
			}
		}

		// Collect pattern distinct edge labels for node-level edge-label degree pre-filter
		std::vector<Edge> pat_elabels;
		std::vector<std::vector<std::pair<uint32_t, uint32_t>>> req_out_el(n1), req_in_el(n1);
		bool use_el_stats = false;
		if constexpr (!std::is_same_v<Edge, Empty>)
		{
			if (g1->OutEdgeCount() > 0 && g2->HasAtLeastEdgeAttrs(2))
			{
				pat_elabels = g1->GetOutEdgeAttrs();
				std::sort(pat_elabels.begin(), pat_elabels.end());
				pat_elabels.erase(std::unique(pat_elabels.begin(), pat_elabels.end()), pat_elabels.end());
				const uint32_t K = static_cast<uint32_t>(pat_elabels.size());
				if (K > 0)
				{
					use_el_stats = true;
					std::vector<uint32_t> tmp(K, 0);
					auto find_k = [&](const Edge& e) -> int32_t {
						auto it = std::lower_bound(pat_elabels.begin(), pat_elabels.end(), e);
						if (it != pat_elabels.end() && *it == e)
							return static_cast<int32_t>(it - pat_elabels.begin());
						return -1;
					};
					for (uint32_t u = 0; u < n1; ++u)
					{
						uint32_t od = g1->OutEdgeCount(u);
						const Edge* oa = g1->GetOutEdgeAttrSet(u);
						for (uint32_t i = 0; i < od; ++i) tmp[find_k(oa[i])]++;
						for (uint32_t k = 0; k < K; ++k)
							if (tmp[k] > 0) { req_out_el[u].emplace_back(k, tmp[k]); tmp[k] = 0; }

						uint32_t ind = g1->InEdgeCount(u);
						const Edge* ia = g1->GetInEdgeAttrSet(u);
						for (uint32_t i = 0; i < ind; ++i) tmp[find_k(ia[i])]++;
						for (uint32_t k = 0; k < K; ++k)
							if (tmp[k] > 0) { req_in_el[u].emplace_back(k, tmp[k]); tmp[k] = 0; }
					}
				}
			}
		}

		// Build per-edge-label target counts lazily only for target nodes whose class appears in g1
		std::vector<uint32_t> targ_el_off;
		std::vector<uint32_t> targ_el_pool;
		if (use_el_stats)
			targ_el_off.assign(n2, UINT32_MAX);

		auto check_el_stats = [&](nodeID_t u, nodeID_t v) -> bool {
			if (!use_el_stats) return true;
			if (req_out_el[u].empty() && req_in_el[u].empty()) return true;
			const uint32_t K = static_cast<uint32_t>(pat_elabels.size());
			uint32_t off = targ_el_off[v];
			if (off == UINT32_MAX)
			{
				off = static_cast<uint32_t>(targ_el_pool.size());
				targ_el_pool.resize(off + 2 * K, 0);
				targ_el_off[v] = off;
				uint32_t* oc = targ_el_pool.data() + off;
				uint32_t* ic = oc + K;
				uint32_t od = g2->OutEdgeCount(v);
				const Edge* oa = g2->GetOutEdgeAttrSet(v);
				for (uint32_t i = 0; i < od; ++i)
				{
					auto it = std::lower_bound(pat_elabels.begin(), pat_elabels.end(), oa[i]);
					if (it != pat_elabels.end() && *it == oa[i])
						oc[it - pat_elabels.begin()]++;
				}
				uint32_t ind = g2->InEdgeCount(v);
				const Edge* ia = g2->GetInEdgeAttrSet(v);
				for (uint32_t i = 0; i < ind; ++i)
				{
					auto it = std::lower_bound(pat_elabels.begin(), pat_elabels.end(), ia[i]);
					if (it != pat_elabels.end() && *it == ia[i])
						ic[it - pat_elabels.begin()]++;
				}
			}
			const uint32_t* oc = targ_el_pool.data() + off;
			const uint32_t* ic = oc + K;
			for (const auto& r : req_out_el[u])
				if (oc[r.first] < r.second) return false;
			for (const auto& r : req_in_el[u])
				if (ic[r.first] < r.second) return false;
			return true;
		};

		// Build initial feasible candidate lists
		std::vector<std::vector<nodeID_t>> init_cands(n1);
		for (uint32_t u = 0; u < n1; ++u)
		{
			const uint32_t cu = class_1[u];
			const uint32_t req_in = g1->InEdgeCount(u);
			const uint32_t req_out = g1->OutEdgeCount(u);
			for (nodeID_t v = 0; v < n2; ++v)
			{
				if (class_2[v] != cu) continue;
				if (g2->InEdgeCount(v) < req_in || g2->OutEdgeCount(v) < req_out) continue;
				if (pat_has_sl[u])
				{
					Edge sl2{};
					if (!g2->HasEdge(v, v, sl2)) continue;
					if constexpr (!std::is_same_v<Edge, Empty>)
						if (!(pat_sl_attr[u] == sl2)) continue;
				}
				else if (!edge_induced && g2->HasSelfLoops() && g2->HasEdge(v, v))
				{
					continue;
				}
				if (!check_el_stats(u, v)) continue;
				init_cands[u].push_back(v);
			}
			if (init_cands[u].empty())
				return res; // Unsatisfiable
		}

		// Order pattern nodes by ascending candidate count so rare nodes validate common ones first
		std::vector<nodeID_t> u_order(n1);
		for (uint32_t u = 0; u < n1; ++u) u_order[u] = u;
		std::sort(u_order.begin(), u_order.end(),
			[&](nodeID_t a, nodeID_t b) { return init_cands[a].size() < init_cands[b].size(); });

		VF3NodeSorter<Node, Edge, SubIsoNodeProbability<Node, Edge>> sorter(g2);
		std::vector<std::vector<nodeID_t>> order_from(n1);
		for (uint32_t u = 0; u < n1; ++u)
			order_from[u] = sorter.SortNodesStartingAt(g1, u);

		std::vector<uint8_t> validated_pair;
		if (!signal_only)
			validated_pair.assign(static_cast<size_t>(n1) * n2, 0);
		std::vector<uint8_t> validated_signal(n2, 0);

		const auto t0 = std::chrono::steady_clock::now();
		using StateL = VF3LightSubState<Node, Node, Edge, Edge>;

		for (nodeID_t u : u_order)
		{
			for (nodeID_t v : init_cands[u])
			{
				if (signal_only ? (validated_signal[v] != 0)
				                : (validated_pair[static_cast<size_t>(u) * n2 + v] != 0))
				{
					continue;
				}

				if (timeout_ms > 0.0)
				{
					double ms = std::chrono::duration<double, std::milli>(
						std::chrono::steady_clock::now() - t0).count();
					if (ms >= timeout_ms)
					{
						res.timed_out = true;
						break;
					}
				}

				res.solver_calls++;
				StateL s(g1, g2, class_1.data(), class_2.data(), nclass,
					order_from[u].data(), edge_induced);
				if (!s.IsFeasiblePair(u, v))
					continue;
				s.AddPair(u, v);

				MatchingEngine<StateL> me(/*storeSolutions=*/true);
				if (me.FindFirstMatching(s) && me.GetSolutionsCount() > 0)
				{
					std::vector<MatchingSolution> sols;
					me.GetSolutions(sols);
					for (const auto& kv : sols[0])
					{
						if (kv.first < n1 && kv.second < n2)
						{
							validated_signal[kv.second] = 1;
							if (!signal_only)
								validated_pair[static_cast<size_t>(kv.first) * n2 + kv.second] = 1;
						}
					}
				}
			}
			if (res.timed_out) break;
		}

		for (nodeID_t v = 0; v < n2; ++v)
			if (validated_signal[v]) res.signal_nodes.push_back(v);

		if (!signal_only)
		{
			for (uint32_t u = 0; u < n1; ++u)
			{
				for (nodeID_t v : init_cands[u])
					if (validated_pair[static_cast<size_t>(u) * n2 + v])
						res.candidates[u].push_back(v);
			}
		}

		return res;
	}
}

#endif // CANDIDATE_VALIDATOR_HPP
