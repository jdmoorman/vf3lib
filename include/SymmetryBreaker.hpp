#ifndef SYMMETRY_BREAKER_HPP
#define SYMMETRY_BREAKER_HPP

#include <algorithm>
#include <cstdint>
#include <limits>
#include <queue>
#include <type_traits>
#include <vector>

#include <ARGraph.hpp>
#include <MatchingEngine.hpp>
#include <NodeClassifier.hpp>
#include <VF3LightSubState.hpp>

namespace vflib
{
	struct SymmetryConstraints
	{
		// For each pattern vertex w, sym_lt[w] lists earlier pattern vertices u
		// (earlier in `order`) that must satisfy core_1[u] < core_1[w].
		std::vector<std::vector<nodeID_t>> sym_lt;
		uint64_t aut_size = 1;
		double aut_size_approx = 1.0;
		bool aut_overflow = false;
		bool has_constraints = false;
	};

	/**
	 * Computes exact Grochow-Kellis / stabilizer-orbit symmetry-breaking constraints
	 * for the pattern graph G1 aligned with the given matching `order`.
	 *
	 * Theorem: For any injective embedding f : V(G1) -> V(G2) (induced or monomorphism),
	 * there is a UNIQUE sigma in Aut(G1) such that g = f o sigma satisfies
	 * g(u) < g(w) for all w in V(G1), u in sym_lt[w].
	 * Moreover, |Aut(G1)| = prod_i |Orbit_{H_i}(order[i])| where H_i fixes order[0..i-1].
	 *
	 * Because each orbit is computed via single-solution (firstOnly) stabilizer queries
	 * closed under discovered generators, even graphs with huge automorphism groups
	 * (e.g. K_n or n-stars with n! automorphisms) finish in O(n^2) tiny queries.
	 */
	template <typename Node, typename Edge>
	SymmetryConstraints ComputeSymmetryConstraints(ARGraph<Node, Edge>* g1,
		const std::vector<nodeID_t>& order)
	{
		SymmetryConstraints res;
		const uint32_t n1 = g1 ? g1->NodeCount() : 0;
		res.sym_lt.resize(n1);
		if (n1 <= 1 || order.size() != n1)
			return res;

		std::vector<uint32_t> pos(n1, 0);
		for (uint32_t i = 0; i < n1; ++i)
			pos[order[i]] = i;

		// Classify pattern vertices by node label and precompute 1-hop structural signatures
		NodeClassifier<Node, Edge> cls(g1);
		std::vector<uint32_t> class_1 = cls.GetClasses();
		const uint32_t nclass = cls.CountClasses();

		std::vector<uint32_t> in_deg(n1), out_deg(n1);
		std::vector<uint8_t> has_sl(n1, 0);
		std::vector<Edge> sl_attr(n1);
		for (uint32_t u = 0; u < n1; ++u)
		{
			in_deg[u] = g1->InEdgeCount(u);
			out_deg[u] = g1->OutEdgeCount(u);
			Edge ea{};
			if (g1->HasEdge(u, u, ea))
			{
				has_sl[u] = 1;
				sl_attr[u] = ea;
			}
		}

		auto same_sig = [&](nodeID_t a, nodeID_t b) -> bool {
			if (class_1[a] != class_1[b] || in_deg[a] != in_deg[b] ||
				out_deg[a] != out_deg[b] || has_sl[a] != has_sl[b])
				return false;
			if (has_sl[a])
			{
				if constexpr (!std::is_same_v<Edge, Empty>)
				{
					if (!(sl_attr[a] == sl_attr[b]))
						return false;
				}
			}
			return true;
		};

		// Fast path: if no two vertices share the same 1-hop signature, Aut(G1) is trivial
		bool any_pair = false;
		for (uint32_t i = 0; i < n1 && !any_pair; ++i)
			for (uint32_t j = i + 1; j < n1; ++j)
				if (same_sig(i, j)) { any_pair = true; break; }
		if (!any_pair)
			return res;

		using AutoState = VF3LightSubState<Node, Node, Edge, Edge>;
		std::vector<nodeID_t> order_mut = order;

		// Pointwise stabilizer chain along `order`
		for (uint32_t i = 0; i < n1; ++i)
		{
			const nodeID_t u = order[i];
			std::vector<uint8_t> in_orbit(n1, 0);
			in_orbit[u] = 1;
			std::vector<std::vector<nodeID_t>> gens;

			auto close_orbit = [&]() {
				std::queue<nodeID_t> q;
				for (uint32_t v = 0; v < n1; ++v)
					if (in_orbit[v]) q.push(v);
				while (!q.empty())
				{
					nodeID_t cur = q.front();
					q.pop();
					for (const auto& gen : gens)
					{
						nodeID_t nxt = gen[cur];
						if (!in_orbit[nxt])
						{
							in_orbit[nxt] = 1;
							q.push(nxt);
						}
					}
				}
			};

			for (uint32_t j = i + 1; j < n1; ++j)
			{
				const nodeID_t w = order[j];
				if (in_orbit[w] || !same_sig(u, w))
					continue;

				// Quick compatibility check against already-fixed prefix order[0..i-1]
				bool prefix_ok = true;
				for (uint32_t k = 0; k < i; ++k)
				{
					nodeID_t p = order[k];
					Edge e1{}, e2{};
					bool h1 = g1->HasEdge(p, u, e1);
					bool h2 = g1->HasEdge(p, w, e2);
					if (h1 != h2) { prefix_ok = false; break; }
					if (h1)
					{
						if constexpr (!std::is_same_v<Edge, Empty>)
							if (!(e1 == e2)) { prefix_ok = false; break; }
					}
					h1 = g1->HasEdge(u, p, e1);
					h2 = g1->HasEdge(w, p, e2);
					if (h1 != h2) { prefix_ok = false; break; }
					if (h1)
					{
						if constexpr (!std::is_same_v<Edge, Empty>)
							if (!(e1 == e2)) { prefix_ok = false; break; }
					}
				}
				if (!prefix_ok)
					continue;

				// Search for a single automorphism fixing order[0..i-1] and mapping u -> w
				AutoState s(g1, g1, class_1.data(), class_1.data(), nclass, order_mut.data(), false);
				for (uint32_t k = 0; k < i; ++k)
					s.AddPair(order[k], order[k]);

				if (!s.IsFeasiblePair(u, w))
					continue;
				s.AddPair(u, w);

				MatchingEngine<AutoState> me(true);
				if (me.FindFirstMatching(s) && me.GetSolutionsCount() > 0)
				{
					std::vector<MatchingSolution> sols;
					me.GetSolutions(sols);
					std::vector<nodeID_t> sigma(n1, NULL_NODE);
					for (const auto& kv : sols[0])
						sigma[kv.first] = kv.second;
					gens.push_back(std::move(sigma));
					in_orbit[w] = 1;
					close_orbit();
				}
			}

			uint64_t orbit_size = 0;
			for (uint32_t v = 0; v < n1; ++v)
			{
				if (in_orbit[v])
				{
					orbit_size++;
					if (v != u)
					{
						res.sym_lt[v].push_back(u);
						res.has_constraints = true;
					}
				}
			}

			res.aut_size_approx *= static_cast<double>(orbit_size);
			if (!res.aut_overflow)
			{
				if (orbit_size > std::numeric_limits<uint64_t>::max() / res.aut_size)
				{
					res.aut_overflow = true;
					res.aut_size = 0;
				}
				else
				{
					res.aut_size *= orbit_size;
				}
			}
		}

		// Transitive reduction of sym_lt DAG so each vertex stores only tight lower bounds
		if (res.has_constraints)
		{
			// reach[w][u] == 1 iff u can reach w via a directed path of length >= 1
			std::vector<std::vector<uint8_t>> reach(n1, std::vector<uint8_t>(n1, 0));
			for (uint32_t idx = 0; idx < n1; ++idx)
			{
				const nodeID_t w = order[idx];
				auto& preds = res.sym_lt[w];
				if (preds.empty()) continue;

				// Sort predecessors in reverse order position (closest in order first)
				std::sort(preds.begin(), preds.end(),
					[&](nodeID_t a, nodeID_t b) { return pos[a] > pos[b]; });

				std::vector<nodeID_t> reduced;
				for (nodeID_t u : preds)
				{
					if (!reach[w][u])
					{
						reduced.push_back(u);
						reach[w][u] = 1;
						for (uint32_t k = 0; k < n1; ++k)
							if (reach[u][k]) reach[w][k] = 1;
					}
				}
				preds = std::move(reduced);
			}
		}

		return res;
	}
}

#endif // SYMMETRY_BREAKER_HPP
