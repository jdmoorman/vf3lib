#ifndef NODE_COVER_MATCHER_HPP
#define NODE_COVER_MATCHER_HPP

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <ARGraph.hpp>
#include <FastCheck.hpp>
#include <NodeClassifier.hpp>
#include <ProbabilityStrategy.hpp>
#include <VF3LightSubState.hpp>
#include <VF3NodeSorter.hpp>

namespace vflib
{
	struct CompactSolution
	{
		std::vector<std::pair<nodeID_t, nodeID_t>> cover_mapping;
		std::vector<std::pair<nodeID_t, std::vector<nodeID_t>>> leaf_candidates;
		uint64_t count = 0;
	};

	struct NodeCoverResult
	{
		uint64_t total_count = 0;
		size_t cover_matches = 0;
		uint32_t cover_size = 0;
		uint32_t indep_size = 0;
		std::vector<nodeID_t> cover_nodes;
		std::vector<nodeID_t> indep_nodes;
		std::vector<CompactSolution> compact_solutions;
		bool truncated = false;
		bool timed_out = false;
	};

	namespace detail
	{
		// Exact minimum vertex cover for small patterns (n <= 24), breaking ties to keep higher-degree hubs in cover.
		inline void exactVertexCoverDFS(const std::vector<uint32_t>& adj_mask,
			uint32_t n, uint32_t current_cover, uint32_t cover_sz,
			uint32_t& best_sz, uint32_t& best_deg_sum, uint32_t& best_mask,
			const std::vector<uint32_t>& deg)
		{
			if (cover_sz > best_sz) return;

			// Find highest-degree vertex that still has an uncovered incident edge
			int32_t pick = -1;
			uint32_t pick_uncov_deg = 0;
			for (uint32_t u = 0; u < n; ++u)
			{
				if ((current_cover >> u) & 1u) continue;
				uint32_t uncov = adj_mask[u] & ~current_cover;
				if (uncov != 0)
				{
					uint32_t d = static_cast<uint32_t>(__builtin_popcount(uncov));
					if (pick == -1 || d > pick_uncov_deg ||
						(d == pick_uncov_deg && deg[u] > deg[static_cast<uint32_t>(pick)]))
					{
						pick = static_cast<int32_t>(u);
						pick_uncov_deg = d;
					}
				}
			}

			if (pick == -1)
			{
				uint32_t dsum = 0;
				for (uint32_t u = 0; u < n; ++u)
					if ((current_cover >> u) & 1u) dsum += deg[u];
				if (cover_sz < best_sz || (cover_sz == best_sz && dsum > best_deg_sum))
				{
					best_sz = cover_sz;
					best_deg_sum = dsum;
					best_mask = current_cover;
				}
				return;
			}

			uint32_t u = static_cast<uint32_t>(pick);
			// Branch 1: include u in cover
			exactVertexCoverDFS(adj_mask, n, current_cover | (1u << u), cover_sz + 1,
				best_sz, best_deg_sum, best_mask, deg);

			// Branch 2: exclude u -> must include all uncovered neighbors of u
			uint32_t uncov_nbrs = adj_mask[u] & ~current_cover;
			uint32_t add_cnt = static_cast<uint32_t>(__builtin_popcount(uncov_nbrs));
			if (cover_sz + add_cnt <= best_sz)
			{
				exactVertexCoverDFS(adj_mask, n, current_cover | uncov_nbrs, cover_sz + add_cnt,
					best_sz, best_deg_sum, best_mask, deg);
			}
		}

		// Compute a small vertex cover of the underlying simple undirected graph of g1 (ignoring self-loops).
		template <typename Node, typename Edge>
		std::vector<uint8_t> ComputeVertexCover(const ARGraph<Node, Edge>* g1)
		{
			const uint32_t n = g1->NodeCount();
			std::vector<uint8_t> in_cover(n, 0);
			if (n <= 1) return in_cover;

			std::vector<std::vector<nodeID_t>> uadj(n);
			for (uint32_t u = 0; u < n; ++u)
			{
				uint32_t od = g1->OutEdgeCount(u);
				for (uint32_t i = 0; i < od; ++i)
				{
					nodeID_t v = g1->GetOutEdge(u, i);
					if (v != u)
					{
						uadj[u].push_back(v);
						uadj[v].push_back(u);
					}
				}
			}
			std::vector<uint32_t> deg(n, 0);
			for (uint32_t u = 0; u < n; ++u)
			{
				std::sort(uadj[u].begin(), uadj[u].end());
				uadj[u].erase(std::unique(uadj[u].begin(), uadj[u].end()), uadj[u].end());
				deg[u] = static_cast<uint32_t>(uadj[u].size());
			}

			if (n <= 24)
			{
				std::vector<uint32_t> adj_mask(n, 0);
				for (uint32_t u = 0; u < n; ++u)
					for (nodeID_t v : uadj[u])
						adj_mask[u] |= (1u << v);

				uint32_t best_sz = n + 1;
				uint32_t best_deg_sum = 0;
				uint32_t best_mask = 0;
				exactVertexCoverDFS(adj_mask, n, 0, 0, best_sz, best_deg_sum, best_mask, deg);
				for (uint32_t u = 0; u < n; ++u)
					if ((best_mask >> u) & 1u) in_cover[u] = 1;
				return in_cover;
			}

			// Greedy max-remaining-degree vertex cover + redundancy pruning for n > 24
			std::vector<uint32_t> rem_deg = deg;
			while (true)
			{
				int32_t best = -1;
				for (uint32_t u = 0; u < n; ++u)
				{
					if (!in_cover[u] && rem_deg[u] > 0)
					{
						if (best == -1 || rem_deg[u] > rem_deg[static_cast<uint32_t>(best)])
							best = static_cast<int32_t>(u);
					}
				}
				if (best == -1) break;
				uint32_t u = static_cast<uint32_t>(best);
				in_cover[u] = 1;
				rem_deg[u] = 0;
				for (nodeID_t v : uadj[u])
					if (!in_cover[v] && rem_deg[v] > 0) rem_deg[v]--;
			}

			// Remove redundant cover vertices (in ascending degree order so hubs stay in cover)
			std::vector<uint32_t> cover_list;
			for (uint32_t u = 0; u < n; ++u)
				if (in_cover[u]) cover_list.push_back(u);
			std::sort(cover_list.begin(), cover_list.end(),
				[&](uint32_t a, uint32_t b) { return deg[a] < deg[b]; });
			for (uint32_t u : cover_list)
			{
				bool all_nbrs_covered = true;
				for (nodeID_t v : uadj[u])
				{
					if (!in_cover[v]) { all_nbrs_covered = false; break; }
				}
				if (all_nbrs_covered) in_cover[u] = 0;
			}
			return in_cover;
		}

		// Exact AllDifferent counter using Node-Cover Equivalence classes (bitmask grouping + component factoring).
		// C[k] must be sorted & unique target candidate lists for independent-set vertex k (0 <= k < K <= 64).
		struct EquivClass
		{
			uint64_t mask;
			uint64_t count;
		};

		inline uint64_t countAllDiffComponent(uint64_t remaining_vars,
			std::vector<EquivClass>& classes,
			const std::vector<std::vector<uint32_t>>& var_to_classes)
		{
			if (remaining_vars == 0) return 1;

			// Pick variable with fewest active equivalence classes (MRV fail-first)
			int32_t best_var = -1;
			uint32_t best_opts = UINT32_MAX;
			uint64_t m = remaining_vars;
			while (m)
			{
				uint32_t v = static_cast<uint32_t>(__builtin_ctzll(m));
				m &= (m - 1);
				uint32_t opts = 0;
				uint64_t total_cands = 0;
				for (uint32_t cid : var_to_classes[v])
				{
					if (classes[cid].count > 0)
					{
						opts++;
						total_cands += classes[cid].count;
					}
				}
				if (total_cands == 0) return 0;
				if (opts < best_opts)
				{
					best_opts = opts;
					best_var = static_cast<int32_t>(v);
					if (opts == 1) break;
				}
			}

			const uint32_t v = static_cast<uint32_t>(best_var);
			const uint64_t next_vars = remaining_vars & ~(1ULL << v);
			uint64_t total = 0;
			for (uint32_t cid : var_to_classes[v])
			{
				uint64_t c = classes[cid].count;
				if (c == 0) continue;
				classes[cid].count = c - 1;
				uint64_t sub = countAllDiffComponent(next_vars, classes, var_to_classes);
				classes[cid].count = c;
				total += c * sub;
			}
			return total;
		}

		inline uint64_t CountAllDiffsSorted(const std::vector<std::vector<nodeID_t>>& cand_lists)
		{
			const uint32_t K = static_cast<uint32_t>(cand_lists.size());
			if (K == 0) return 1;
			for (uint32_t k = 0; k < K; ++k)
				if (cand_lists[k].empty()) return 0;
			if (K == 1) return cand_lists[0].size();
			if (K == 2)
			{
				// Fast O(|C0| + |C1|) sorted two-pointer overlap
				const auto& a = cand_lists[0];
				const auto& b = cand_lists[1];
				size_t i = 0, j = 0, overlap = 0;
				while (i < a.size() && j < b.size())
				{
					if (a[i] == b[j]) { overlap++; i++; j++; }
					else if (a[i] < b[j]) i++;
					else j++;
				}
				return static_cast<uint64_t>(a.size()) * static_cast<uint64_t>(b.size()) - overlap;
			}

			// Group world candidates by their bitmask of feasible independent-set vertices (Node Cover Equivalence)
			std::unordered_map<nodeID_t, uint64_t> node_mask;
			size_t approx_total = 0;
			for (uint32_t k = 0; k < K; ++k) approx_total += cand_lists[k].size();
			node_mask.reserve(approx_total);
			for (uint32_t k = 0; k < K; ++k)
			{
				const uint64_t bit = 1ULL << k;
				for (nodeID_t v : cand_lists[k])
					node_mask[v] |= bit;
			}

			std::unordered_map<uint64_t, uint64_t> mask_counts;
			mask_counts.reserve(node_mask.size());
			for (const auto& kv : node_mask)
				mask_counts[kv.second]++;

			std::vector<EquivClass> classes;
			classes.reserve(mask_counts.size());
			std::vector<std::vector<uint32_t>> var_to_classes(K);
			for (const auto& kv : mask_counts)
			{
				uint32_t cid = static_cast<uint32_t>(classes.size());
				classes.push_back(EquivClass{kv.first, kv.second});
				uint64_t m = kv.first;
				while (m)
				{
					uint32_t v = static_cast<uint32_t>(__builtin_ctzll(m));
					m &= (m - 1);
					var_to_classes[v].push_back(cid);
				}
			}

			// Factor independent components of the variable-class bipartite graph
			uint64_t unvisited = (K == 64) ? ~0ULL : ((1ULL << K) - 1ULL);
			uint64_t product = 1;
			while (unvisited)
			{
				uint32_t start = static_cast<uint32_t>(__builtin_ctzll(unvisited));
				uint64_t comp = 1ULL << start;
				uint64_t frontier = comp;
				while (frontier)
				{
					uint32_t v = static_cast<uint32_t>(__builtin_ctzll(frontier));
					frontier &= (frontier - 1);
					for (uint32_t cid : var_to_classes[v])
					{
						uint64_t newly = classes[cid].mask & ~comp;
						comp |= newly;
						frontier |= newly;
					}
				}
				unvisited &= ~comp;
				uint64_t comp_cnt = countAllDiffComponent(comp, classes, var_to_classes);
				if (comp_cnt == 0) return 0;
				product *= comp_cnt;
			}
			return product;
		}
	} // namespace detail

	/**
	 * Monomorphism (edge-induced) counting and compact-solution enumeration via
	 * Vertex Cover + Node-Cover Equivalence AllDifferent factoring
	 * (Moorman et al., IEEE TNSE 2021 §3.1; Yang et al., arXiv:2301.03161 §IV & §VI).
	 *
	 * Matches a minimum vertex cover N of G1 via VF3LightSubState, then computes the
	 * exact candidate lists C[u] for every remaining independent-set vertex u in V1 \ N
	 * and counts valid injective assignments via Node-Cover Equivalence classes without
	 * branching through leaf permutations.
	 */
	template <typename Node, typename Edge>
	NodeCoverResult MatchNodeCoverMonomorphism(
		ARGraph<Node, Edge>* g1,
		ARGraph<Node, Edge>* g2,
		bool store_compact_solutions = false,
		size_t max_compact_solutions = 0,
		double timeout_ms = 0.0)
	{
		NodeCoverResult res;
		const uint32_t n1 = g1 ? g1->NodeCount() : 0;
		const uint32_t n2 = g2 ? g2->NodeCount() : 0;
		if (n1 == 0 || n1 > n2) return res;

		FastCheck<Node, Node, Edge, Edge> fc(g1, g2);
		if (!fc.CheckSubgraphIsomorphism()) return res;

		NodeClassifier<Node, Edge> targ_cls(g2);
		NodeClassifier<Node, Edge> patt_cls(g1, targ_cls);
		std::vector<uint32_t> class_1 = patt_cls.GetClasses();
		std::vector<uint32_t> class_2 = targ_cls.GetClasses();
		const uint32_t nclass = patt_cls.CountClasses();

		std::vector<uint8_t> in_cover = detail::ComputeVertexCover(g1);
		uint32_t cover_sz = 0;
		for (uint32_t u = 0; u < n1; ++u)
			if (in_cover[u]) cover_sz++;

		// If independent set exceeds 64 vertices (bitmask limit), promote extras into cover
		if (n1 - cover_sz > 64)
		{
			for (uint32_t u = 0; u < n1 && (n1 - cover_sz > 64); ++u)
			{
				if (!in_cover[u]) { in_cover[u] = 1; cover_sz++; }
			}
		}

		VF3NodeSorter<Node, Edge, SubIsoNodeProbability<Node, Edge>> sorter(g2);
		std::vector<nodeID_t> order = sorter.SortNodesWithPrefix(g1, in_cover);

		res.cover_size = cover_sz;
		res.indep_size = n1 - cover_sz;
		res.cover_nodes.assign(order.begin(), order.begin() + cover_sz);
		res.indep_nodes.assign(order.begin() + cover_sz, order.end());

		using StateL = VF3LightSubState<Node, Node, Edge, Edge>;
		StateL root(g1, g2, class_1.data(), class_2.data(), nclass, order.data(), /*edgeInduced=*/true);

		EqualityComparator<Edge, Edge> ef;
		const auto t0 = std::chrono::steady_clock::now();
		uint32_t tick = 0;
		auto check_timeout = [&]() -> bool {
			if (timeout_ms <= 0.0) return false;
			if ((++tick & 0xFFu) != 0) return false;
			double ms = std::chrono::duration<double, std::milli>(
				std::chrono::steady_clock::now() - t0).count();
			if (ms >= timeout_ms) { res.timed_out = true; return true; }
			return false;
		};

		// Collect sorted candidate list for an independent-set vertex u given cover state `s`
		auto collect_indep_cands = [&](StateL& s, nodeID_t u, std::vector<nodeID_t>& out) -> bool {
			out.clear();
			const uint32_t c = class_1[u];
			const auto& preds = s.GetAllPreds(u);
			const nodeID_t* core_1 = s.GetCore1();
			const nodeID_t* core_2 = s.GetCore2();

			if (!preds.empty())
			{
				nodeID_t best_p = NULL_NODE;
				nodeDir_t best_dir = NODE_DIR_NONE;
				Edge best_eattr{};
				uint32_t best_deg = UINT32_MAX;
				for (const auto& pr : preds)
				{
					nodeID_t tp = core_1[pr.node];
					uint32_t deg = (pr.dir == NODE_DIR_IN) ? g2->InEdgeCount(tp) : g2->OutEdgeCount(tp);
					if (deg < best_deg)
					{
						best_deg = deg;
						best_p = tp;
						best_dir = pr.dir;
						best_eattr = pr.eattr;
						if (deg == 0) return false;
					}
				}
				const bool is_in = (best_dir == NODE_DIR_IN);
				const nodeID_t* nbrs = is_in ? g2->GetInEdgeSet(best_p) : g2->GetOutEdgeSet(best_p);
				if constexpr (!std::is_same_v<Edge, Empty>)
				{
					const Edge* eattrs = is_in ? g2->GetInEdgeAttrSet(best_p) : g2->GetOutEdgeAttrSet(best_p);
					for (uint32_t i = 0; i < best_deg; ++i)
					{
						Edge pe1 = best_eattr;
						Edge pe2 = eattrs[i];
						if (!ef(pe1, pe2)) continue;
						nodeID_t cand = nbrs[i];
						if (core_2[cand] == NULL_NODE && class_2[cand] == c && s.IsFeasiblePair(u, cand))
							out.push_back(cand);
					}
				}
				else
				{
					for (uint32_t i = 0; i < best_deg; ++i)
					{
						nodeID_t cand = nbrs[i];
						if (core_2[cand] == NULL_NODE && class_2[cand] == c && s.IsFeasiblePair(u, cand))
							out.push_back(cand);
					}
				}
			}
			else
			{
				for (nodeID_t cand = 0; cand < n2; ++cand)
				{
					if (core_2[cand] == NULL_NODE && class_2[cand] == c && s.IsFeasiblePair(u, cand))
						out.push_back(cand);
				}
			}
			return !out.empty();
		};

		std::vector<std::vector<nodeID_t>> cand_lists(res.indep_size);

		auto dfs = [&](auto&& self, StateL& s) -> bool {
			if (check_timeout()) return true;

			if (s.CoreLen() == cover_sz)
			{
				for (uint32_t k = 0; k < res.indep_size; ++k)
				{
					if (!collect_indep_cands(s, res.indep_nodes[k], cand_lists[k]))
						return false;
				}
				uint64_t ways = detail::CountAllDiffsSorted(cand_lists);
				if (ways > 0)
				{
					res.total_count += ways;
					res.cover_matches++;
					if (store_compact_solutions)
					{
						CompactSolution cs;
						cs.count = ways;
						const nodeID_t* c1 = s.GetCore1();
						cs.cover_mapping.reserve(cover_sz);
						for (nodeID_t u : res.cover_nodes)
							cs.cover_mapping.emplace_back(u, c1[u]);
						cs.leaf_candidates.reserve(res.indep_size);
						for (uint32_t k = 0; k < res.indep_size; ++k)
							cs.leaf_candidates.emplace_back(res.indep_nodes[k], cand_lists[k]);
						res.compact_solutions.push_back(std::move(cs));
						if (max_compact_solutions > 0 && res.compact_solutions.size() >= max_compact_solutions)
						{
							res.truncated = true;
							return true;
						}
					}
				}
				return false;
			}

			nodeID_t p1 = NULL_NODE, p2 = NULL_NODE;
			while (s.NextPair(&p1, &p2, p1, p2))
			{
				if (check_timeout()) return true;
				if (s.IsFeasiblePair(p1, p2))
				{
					StateL child(s);
					child.AddPair(p1, p2);
					if (self(self, child))
						return true;
				}
			}
			return false;
		};

		dfs(dfs, root);
		return res;
	}
}

#endif // NODE_COVER_MATCHER_HPP
