#ifndef VF3LIGHT_SUB_STATE_HPP
#define VF3LIGHT_SUB_STATE_HPP

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

#include <ARGraph.hpp>
#include <State.hpp>

namespace vflib
{
	namespace detail
	{
		template <typename Edge1>
		struct PredEntry
		{
			nodeID_t node;
			nodeDir_t dir;
			Edge1 eattr;
		};

		template <typename Edge1>
		struct VF3LightMeta
		{
			std::vector<std::vector<PredEntry<Edge1>>> all_preds;
			std::vector<std::vector<std::pair<nodeID_t, Edge1>>> mapped_out;
			std::vector<std::vector<std::pair<nodeID_t, Edge1>>> mapped_in;
			std::vector<uint8_t> has_self_loop;
			std::vector<Edge1> self_loop_attr;
			std::vector<std::vector<nodeID_t>> sym_lt;
			bool has_sym_lt = false;

			template <typename Node1>
			VF3LightMeta(ARGraph<Node1, Edge1>* g1, const nodeID_t* order,
				const std::vector<std::vector<nodeID_t>>* sym_constraints = nullptr)
				: all_preds(g1->NodeCount()),
				  mapped_out(g1->NodeCount()),
				  mapped_in(g1->NodeCount()),
				  has_self_loop(g1->NodeCount(), 0),
				  self_loop_attr(g1->NodeCount())
			{
				const uint32_t n1 = g1->NodeCount();
				if (sym_constraints && sym_constraints->size() == n1)
				{
					sym_lt = *sym_constraints;
					for (const auto& v : sym_lt)
					{
						if (!v.empty()) { has_sym_lt = true; break; }
					}
				}
				std::vector<uint8_t> inserted(n1, 0);
				for (nodeID_t depth = 0; depth < n1; ++depth)
				{
					nodeID_t node = order[depth];
					inserted[node] = 1;

					uint32_t in_cnt = g1->InEdgeCount(node);
					for (uint32_t e = 0; e < in_cnt; ++e)
					{
						Edge1 eattr;
						nodeID_t other = g1->GetInEdge(node, e, eattr);
						if (!inserted[other])
						{
							all_preds[other].push_back(PredEntry<Edge1>{node, NODE_DIR_IN, eattr});
							mapped_out[other].emplace_back(node, eattr);
						}
					}

					uint32_t out_cnt = g1->OutEdgeCount(node);
					for (uint32_t e = 0; e < out_cnt; ++e)
					{
						Edge1 eattr;
						nodeID_t other = g1->GetOutEdge(node, e, eattr);
						if (other == node)
						{
							has_self_loop[node] = 1;
							self_loop_attr[node] = eattr;
						}
						else if (!inserted[other])
						{
							all_preds[other].push_back(PredEntry<Edge1>{node, NODE_DIR_OUT, eattr});
							mapped_in[other].emplace_back(node, eattr);
						}
					}
				}
			}
		};

		// Storage policy for serial backtracking (shared core arrays, zero atomic refcount per step)
		template <typename Edge1, bool Parallel>
		struct VF3LightCoreStorage;

		template <typename Edge1>
		struct VF3LightCoreStorage<Edge1, false>
		{
			using MetaPtr = const VF3LightMeta<Edge1>*;

			nodeID_t* core_1 = nullptr;
			uint64_t* used_2 = nullptr;
			int64_t* share_count = nullptr;
			MetaPtr meta = nullptr;

			VF3LightCoreStorage() = default;

			template <typename Node1>
			VF3LightCoreStorage(ARGraph<Node1, Edge1>* g1, uint32_t n2, const nodeID_t* order,
				const std::vector<std::vector<nodeID_t>>* sym_lt = nullptr)
				: core_1(new nodeID_t[g1->NodeCount()]),
				  used_2(new uint64_t[(n2 + 63u) >> 6]()),
				  share_count(new int64_t(1)),
				  meta(new VF3LightMeta<Edge1>(g1, order, sym_lt))
			{
				const uint32_t n1 = g1->NodeCount();
				for (uint32_t i = 0; i < n1; ++i) core_1[i] = NULL_NODE;
			}

			VF3LightCoreStorage(const VF3LightCoreStorage& o)
				: core_1(o.core_1),
				  used_2(o.used_2),
				  share_count(o.share_count),
				  meta(o.meta)
			{
				if (share_count) ++(*share_count);
			}

			VF3LightCoreStorage& operator=(const VF3LightCoreStorage&) = delete;

			inline bool IsUsed2(nodeID_t v) const
			{
				return ((used_2[v >> 6] >> (v & 63u)) & 1ULL) != 0;
			}

			inline void SetUsed2(nodeID_t v)
			{
				used_2[v >> 6] |= (1ULL << (v & 63u));
			}

			inline void ClearUsed2(nodeID_t v)
			{
				used_2[v >> 6] &= ~(1ULL << (v & 63u));
			}

			void Release(nodeID_t& added_node1, uint32_t& core_len, uint32_t orig_core_len)
			{
				if (!share_count) return;
				if (--(*share_count) > 0)
				{
					if (added_node1 != NULL_NODE && orig_core_len < core_len)
					{
						nodeID_t node2 = core_1[added_node1];
						core_1[added_node1] = NULL_NODE;
						ClearUsed2(node2);
						core_len = orig_core_len;
						added_node1 = NULL_NODE;
					}
				}
				else
				{
					delete[] core_1;
					delete[] used_2;
					delete share_count;
					delete meta;
				}
			}
		};

		// Storage policy for parallel search (compact O(|V1|) core_1 + shared immutable metadata;
		// workers bind a reusable thread-local 1-bit used_2 bitset in O(core_len) on pop)
		template <typename Edge1>
		struct VF3LightCoreStorage<Edge1, true>
		{
			std::vector<nodeID_t> core_1;
			uint64_t* bound_used_2 = nullptr;
			std::shared_ptr<const VF3LightMeta<Edge1>> meta;

			VF3LightCoreStorage() = default;

			template <typename Node1>
			VF3LightCoreStorage(ARGraph<Node1, Edge1>* g1, uint32_t, const nodeID_t* order,
				const std::vector<std::vector<nodeID_t>>* sym_lt = nullptr)
				: core_1(g1->NodeCount(), NULL_NODE),
				  bound_used_2(nullptr),
				  meta(std::make_shared<VF3LightMeta<Edge1>>(g1, order, sym_lt))
			{}

			VF3LightCoreStorage(const VF3LightCoreStorage& o)
				: core_1(o.core_1),
				  bound_used_2(nullptr),
				  meta(o.meta)
			{}

			VF3LightCoreStorage& operator=(const VF3LightCoreStorage& o)
			{
				if (this != &o)
				{
					core_1 = o.core_1;
					bound_used_2 = nullptr;
					meta = o.meta;
				}
				return *this;
			}

			inline bool IsUsed2(nodeID_t v) const
			{
				if (bound_used_2)
					return ((bound_used_2[v >> 6] >> (v & 63u)) & 1ULL) != 0;
				for (nodeID_t t : core_1)
					if (t == v) return true;
				return false;
			}

			inline void SetUsed2(nodeID_t v)
			{
				if (bound_used_2)
					bound_used_2[v >> 6] |= (1ULL << (v & 63u));
			}

			inline void ClearUsed2(nodeID_t v)
			{
				if (bound_used_2)
					bound_used_2[v >> 6] &= ~(1ULL << (v & 63u));
			}

			void Release(nodeID_t&, uint32_t&, uint32_t) {}
		};
	}

	/*----------------------------------------------------------
	 * Unified VF3-Light / VF3-Parallel Subgraph Isomorphism State.
	 * Parallel == false: shared backtracking arrays (O(1) copy/undo).
	 * Parallel == true:  owned core vectors (thread-safe state copies).
	 ---------------------------------------------------------*/
	template <typename Node1, typename Node2,
		typename Edge1, typename Edge2,
		typename NodeComparisonFunctor = EqualityComparator<Node1, Node2>,
		typename EdgeComparisonFunctor = EqualityComparator<Edge1, Edge2>,
		bool Parallel = false>
	class VF3LightSubState
	{
	private:
		NodeComparisonFunctor nf;
		EdgeComparisonFunctor ef;

		ARGraph<Node1, Edge1>* g1 = nullptr;
		ARGraph<Node2, Edge2>* g2 = nullptr;

		uint32_t n1 = 0;
		uint32_t n2 = 0;
		const nodeID_t* order = nullptr;

		uint32_t core_len = 0;
		uint32_t orig_core_len = 0;
		nodeID_t added_node1 = NULL_NODE;
		bool edgeInduced = false;

		detail::VF3LightCoreStorage<Edge1, Parallel> storage;

		// Per-state candidate iteration cursor
		uint32_t last_candidate_index = 0;
		nodeID_t active_pred_node = NULL_NODE;
		nodeID_t active_pred_pair = NULL_NODE;
		nodeDir_t active_pred_dir = NODE_DIR_NONE;
		Edge1 active_pred_eattr{};
		nodeID_t last_verified_n1 = NULL_NODE;
		nodeID_t last_verified_n2 = NULL_NODE;

		uint32_t* class_1 = nullptr;
		uint32_t* class_2 = nullptr;
		uint32_t classes_count = 0;

		static inline uint32_t bitWidth(uint32_t x)
		{
			return 32u - static_cast<uint32_t>(__builtin_clz(x));
		}

	public:
		VF3LightSubState() = default;

		VF3LightSubState(ARGraph<Node1, Edge1>* ag1, ARGraph<Node2, Edge2>* ag2,
			uint32_t* class_1, uint32_t* class_2, uint32_t nclass,
			nodeID_t* order = nullptr, bool edgeInduced = false,
			const std::vector<std::vector<nodeID_t>>* sym_lt = nullptr)
			: g1(ag1),
			  g2(ag2),
			  n1(ag1->NodeCount()),
			  n2(ag2->NodeCount()),
			  order(order),
			  core_len(0),
			  orig_core_len(0),
			  added_node1(NULL_NODE),
			  edgeInduced(edgeInduced),
			  storage(ag1, ag2->NodeCount(), order, sym_lt),
			  class_1(class_1),
			  class_2(class_2),
			  classes_count(nclass)
		{
			assert(class_1 != nullptr && class_2 != nullptr);
		}

		VF3LightSubState(const VF3LightSubState& state)
			: nf(state.nf),
			  ef(state.ef),
			  g1(state.g1),
			  g2(state.g2),
			  n1(state.n1),
			  n2(state.n2),
			  order(state.order),
			  core_len(state.core_len),
			  orig_core_len(state.core_len),
			  added_node1(NULL_NODE),
			  edgeInduced(state.edgeInduced),
			  storage(state.storage),
			  last_candidate_index(state.last_candidate_index),
			  active_pred_pair(NULL_NODE),
			  active_pred_dir(NODE_DIR_NONE),
			  active_pred_eattr(),
			  class_1(state.class_1),
			  class_2(state.class_2),
			  classes_count(state.classes_count)
		{}

		template <bool P = Parallel, typename std::enable_if<P, int>::type = 0>
		VF3LightSubState& operator=(const VF3LightSubState& state)
		{
			if (this != &state)
			{
				nf = state.nf;
				ef = state.ef;
				g1 = state.g1;
				g2 = state.g2;
				n1 = state.n1;
				n2 = state.n2;
				order = state.order;
				core_len = orig_core_len = state.core_len;
				added_node1 = NULL_NODE;
				edgeInduced = state.edgeInduced;
				storage = state.storage;
				last_candidate_index = state.last_candidate_index;
				active_pred_pair = NULL_NODE;
				active_pred_dir = NODE_DIR_NONE;
				active_pred_eattr = Edge1{};
				class_1 = state.class_1;
				class_2 = state.class_2;
				classes_count = state.classes_count;
			}
			return *this;
		}

		~VF3LightSubState()
		{
			storage.Release(added_node1, core_len, orig_core_len);
		}

		struct CursorState
		{
			uint32_t last_candidate_index;
			nodeID_t active_pred_node;
			nodeID_t active_pred_pair;
			nodeDir_t active_pred_dir;
			Edge1 active_pred_eattr;
			nodeID_t last_verified_n1;
			nodeID_t last_verified_n2;
		};

		inline CursorState SaveCursor() const
		{
			return CursorState{
				last_candidate_index,
				active_pred_node,
				active_pred_pair,
				active_pred_dir,
				active_pred_eattr,
				last_verified_n1,
				last_verified_n2
			};
		}

		inline void RestoreCursor(const CursorState& cs)
		{
			last_candidate_index = cs.last_candidate_index;
			active_pred_node = cs.active_pred_node;
			active_pred_pair = cs.active_pred_pair;
			active_pred_dir = cs.active_pred_dir;
			active_pred_eattr = cs.active_pred_eattr;
			last_verified_n1 = cs.last_verified_n1;
			last_verified_n2 = cs.last_verified_n2;
		}

		inline void BindUsed2(uint64_t* buf)
		{
			if constexpr (Parallel)
			{
				storage.bound_used_2 = buf;
				for (uint32_t i = 0; i < core_len; ++i)
				{
					nodeID_t v = storage.core_1[order[i]];
					if (v != NULL_NODE)
						buf[v >> 6] |= (1ULL << (v & 63u));
				}
			}
			else
			{
				(void)buf;
			}
		}

		inline void UnbindUsed2()
		{
			if constexpr (Parallel)
			{
				if (storage.bound_used_2)
				{
					uint64_t* buf = storage.bound_used_2;
					for (uint32_t i = 0; i < core_len; ++i)
					{
						nodeID_t v = storage.core_1[order[i]];
						if (v != NULL_NODE)
							buf[v >> 6] &= ~(1ULL << (v & 63u));
					}
					storage.bound_used_2 = nullptr;
				}
			}
		}

		inline void PushPairInPlace(nodeID_t node1, nodeID_t node2)
		{
			assert(node1 < n1 && node2 < n2);
			core_len++;
			last_verified_n1 = NULL_NODE;
			storage.core_1[node1] = node2;
			storage.SetUsed2(node2);
		}

		inline void PopPairInPlace(nodeID_t node1, nodeID_t node2)
		{
			core_len--;
			storage.core_1[node1] = NULL_NODE;
			storage.ClearUsed2(node2);
		}

		inline ARGraph<Node1, Edge1>* GetGraph1() const { return g1; }
		inline ARGraph<Node2, Edge2>* GetGraph2() const { return g2; }
		inline uint32_t CoreLen() const { return core_len; }
		inline bool IsGoal() const { return core_len == n1; }
		inline bool IsDead() const { return false; }
		inline const nodeID_t* GetCore1() const { return &storage.core_1[0]; }
		inline bool IsTargetUsed(nodeID_t v) const { return storage.IsUsed2(v); }
		inline const nodeID_t* GetOrder() const { return order; }
		inline const std::vector<detail::PredEntry<Edge1>>& GetAllPreds(nodeID_t u) const
		{
			return storage.meta->all_preds[u];
		}

		inline void GetCoreSet(std::vector<std::pair<nodeID_t, nodeID_t>>& core) const
		{
			core.resize(n1);
			for (uint32_t i = 0; i < n1; ++i)
			{
				if (storage.core_1[i] != NULL_NODE)
					core[i] = std::pair<nodeID_t, nodeID_t>(i, storage.core_1[i]);
			}
		}

		bool NextPair(nodeID_t* pn1, nodeID_t* pn2,
			nodeID_t prev_n1 = NULL_NODE, nodeID_t prev_n2 = NULL_NODE)
		{
			(void)prev_n1;
			const nodeID_t curr_n1 = order[core_len];
			const uint32_t c = class_1[curr_n1];
			const bool single_class = (classes_count == 1);
			const auto& preds = storage.meta->all_preds[curr_n1];

			nodeID_t sym_lb = 0;
			bool has_sym_lb = false;
			if (prev_n2 == NULL_NODE && storage.meta->has_sym_lt)
			{
				for (nodeID_t u : storage.meta->sym_lt[curr_n1])
				{
					nodeID_t t = storage.core_1[u];
					if (t != NULL_NODE && (!has_sym_lb || t > sym_lb))
					{
						sym_lb = t;
						has_sym_lb = true;
					}
				}
			}

			if (!preds.empty())
			{
				if (prev_n2 == NULL_NODE)
				{
					last_candidate_index = 0;
					if (preds.size() == 1)
					{
						active_pred_node = preds[0].node;
						active_pred_pair = storage.core_1[preds[0].node];
						active_pred_dir = preds[0].dir;
						active_pred_eattr = preds[0].eattr;
					}
					else
					{
						uint32_t best_deg = UINT32_MAX;
						for (const auto& pr : preds)
						{
							nodeID_t target_p = storage.core_1[pr.node];
							uint32_t deg = (pr.dir == NODE_DIR_IN)
								? g2->InEdgeCount(target_p)
								: g2->OutEdgeCount(target_p);
							if (deg < best_deg)
							{
								best_deg = deg;
								active_pred_node = pr.node;
								active_pred_pair = target_p;
								active_pred_dir = pr.dir;
								active_pred_eattr = pr.eattr;
								if (deg == 0) break;
							}
						}
					}
				}
				else
				{
					last_candidate_index++;
				}

				const bool is_in = (active_pred_dir == NODE_DIR_IN);
				const uint32_t pred_set_size = is_in
					? g2->InEdgeCount(active_pred_pair)
					: g2->OutEdgeCount(active_pred_pair);
				const nodeID_t* nbrs = is_in
					? g2->GetInEdgeSet(active_pred_pair)
					: g2->GetOutEdgeSet(active_pred_pair);

				if (has_sym_lb && pred_set_size > 0)
				{
					last_candidate_index = static_cast<uint32_t>(
						std::upper_bound(nbrs, nbrs + pred_set_size, sym_lb) - nbrs);
				}

				if constexpr (!std::is_same_v<Edge1, Empty> || !std::is_same_v<Edge2, Empty>)
				{
					const Edge2* eattrs = is_in
						? g2->GetInEdgeAttrSet(active_pred_pair)
						: g2->GetOutEdgeAttrSet(active_pred_pair);
					if (single_class)
					{
						while (last_candidate_index < pred_set_size)
						{
							Edge1 pe1 = active_pred_eattr;
							Edge2 pe2 = eattrs[last_candidate_index];
							if (ef(pe1, pe2))
							{
								nodeID_t cand = nbrs[last_candidate_index];
								if (!storage.IsUsed2(cand))
								{
									last_verified_n1 = curr_n1;
									last_verified_n2 = cand;
									*pn1 = curr_n1;
									*pn2 = cand;
									return true;
								}
							}
							last_candidate_index++;
						}
					}
					else
					{
						while (last_candidate_index < pred_set_size)
						{
							Edge1 pe1 = active_pred_eattr;
							Edge2 pe2 = eattrs[last_candidate_index];
							if (ef(pe1, pe2))
							{
								nodeID_t cand = nbrs[last_candidate_index];
								if (!storage.IsUsed2(cand) && class_2[cand] == c)
								{
									last_verified_n1 = curr_n1;
									last_verified_n2 = cand;
									*pn1 = curr_n1;
									*pn2 = cand;
									return true;
								}
							}
							last_candidate_index++;
						}
					}
				}
				else
				{
					if (single_class)
					{
						while (last_candidate_index < pred_set_size)
						{
							nodeID_t cand = nbrs[last_candidate_index];
							if (!storage.IsUsed2(cand))
							{
								last_verified_n1 = curr_n1;
								last_verified_n2 = cand;
								*pn1 = curr_n1;
								*pn2 = cand;
								return true;
							}
							last_candidate_index++;
						}
					}
					else
					{
						while (last_candidate_index < pred_set_size)
						{
							nodeID_t cand = nbrs[last_candidate_index];
							if (!storage.IsUsed2(cand) && class_2[cand] == c)
							{
								last_verified_n1 = curr_n1;
								last_verified_n2 = cand;
								*pn1 = curr_n1;
								*pn2 = cand;
								return true;
							}
							last_candidate_index++;
						}
					}
				}
				last_verified_n1 = NULL_NODE;
				return false;
			}
			else
			{
				last_verified_n1 = NULL_NODE;
				if (prev_n2 == NULL_NODE)
					prev_n2 = has_sym_lb ? (sym_lb + 1) : 0;
				else
					prev_n2++;

				if (single_class)
				{
					while (prev_n2 < n2 && storage.IsUsed2(prev_n2))
						prev_n2++;
				}
				else
				{
					while (prev_n2 < n2 &&
						(storage.IsUsed2(prev_n2) || class_2[prev_n2] != c))
					{
						prev_n2++;
					}
				}

				if (prev_n2 < n2)
				{
					*pn1 = curr_n1;
					*pn2 = prev_n2;
					return true;
				}
				return false;
			}
		}

		bool IsFeasiblePair(nodeID_t node1, nodeID_t node2)
		{
			assert(node1 < n1);
			assert(node2 < n2);
			assert(storage.core_1[node1] == NULL_NODE);
			assert(!storage.IsUsed2(node2));

			if (storage.meta->has_sym_lt)
			{
				for (nodeID_t u : storage.meta->sym_lt[node1])
				{
					nodeID_t t = storage.core_1[u];
					if (t != NULL_NODE && node2 <= t)
						return false;
				}
			}

			if (!nf(g1->GetNodeAttr(node1), g2->GetNodeAttr(node2)))
				return false;

			if (g1->InEdgeCount(node1) > g2->InEdgeCount(node2)
				|| g1->OutEdgeCount(node1) > g2->OutEdgeCount(node2))
				return false;

			Edge2 eattr2;

			// Verify self-loop feasibility
			if (storage.meta->has_self_loop[node1])
			{
				Edge1 sl1 = storage.meta->self_loop_attr[node1];
				if (!g2->HasEdge(node2, node2, eattr2) || !ef(sl1, eattr2))
					return false;
			}
			else if (!edgeInduced && g2->HasSelfLoops() && g2->HasEdge(node2, node2))
			{
				return false;
			}

			const bool pred_verified = (node1 == last_verified_n1 && node2 == last_verified_n2);
			const bool skip_out = pred_verified && (active_pred_dir == NODE_DIR_IN);
			const bool skip_in  = pred_verified && (active_pred_dir == NODE_DIR_OUT);

			// Verify required out-edges to already-mapped pattern predecessors
			const auto& m_out = storage.meta->mapped_out[node1];
			if (!(skip_out && m_out.size() == 1))
			{
				for (const auto& pr : m_out)
				{
					if (skip_out && pr.first == active_pred_node)
						continue;
					Edge1 eattr1 = pr.second;
					if (!g2->HasEdge(node2, storage.core_1[pr.first], eattr2) || !ef(eattr1, eattr2))
						return false;
				}
			}

			// Verify required in-edges from already-mapped pattern predecessors
			const auto& m_in = storage.meta->mapped_in[node1];
			if (!(skip_in && m_in.size() == 1))
			{
				for (const auto& pr : m_in)
				{
					if (skip_in && pr.first == active_pred_node)
						continue;
					Edge1 eattr1 = pr.second;
					if (!g2->HasEdge(storage.core_1[pr.first], node2, eattr2) || !ef(eattr1, eattr2))
						return false;
				}
			}

			// Verify node-induced non-edge constraints against already-mapped vertices.
			// Because all required edges above were verified, node2 has no forbidden edges to
			// mapped vertices iff its mapped out/in counts equal m_out.size() / m_in.size().
			if (!edgeInduced)
			{
				const uint32_t out_req = static_cast<uint32_t>(m_out.size());
				if (out_req < core_len)
				{
					const uint32_t out2 = g2->OutEdgeCount(node2);
					if (out2 > 0 && out2 > (core_len - out_req) * bitWidth(out2))
					{
						for (uint32_t i = 0; i < core_len; ++i)
						{
							nodeID_t other1 = order[i];
							if (!g1->HasEdge(node1, other1) && g2->HasEdge(node2, storage.core_1[other1]))
								return false;
						}
					}
					else
					{
						uint32_t mapped_cnt = 0;
						const nodeID_t* out2_nbrs = g2->GetOutEdgeSet(node2);
						for (uint32_t i = 0; i < out2; ++i)
						{
							if (storage.IsUsed2(out2_nbrs[i]) && ++mapped_cnt > out_req)
								return false;
						}
					}
				}

				const uint32_t in_req = static_cast<uint32_t>(m_in.size());
				if (in_req < core_len)
				{
					const uint32_t in2 = g2->InEdgeCount(node2);
					if (in2 > 0 && in2 > (core_len - in_req) * bitWidth(in2))
					{
						for (uint32_t i = 0; i < core_len; ++i)
						{
							nodeID_t other1 = order[i];
							if (!g1->HasEdge(other1, node1) && g2->HasEdge(storage.core_1[other1], node2))
								return false;
						}
					}
					else
					{
						uint32_t mapped_cnt = 0;
						const nodeID_t* in2_nbrs = g2->GetInEdgeSet(node2);
						for (uint32_t i = 0; i < in2; ++i)
						{
							if (storage.IsUsed2(in2_nbrs[i]) && ++mapped_cnt > in_req)
								return false;
						}
					}
				}
			}

			return true;
		}

		void AddPair(nodeID_t node1, nodeID_t node2)
		{
			assert(node1 < n1);
			assert(node2 < n2);
			assert(core_len < n1);
			assert(core_len < n2);
			assert(class_1[node1] == class_2[node2]);

			core_len++;
			added_node1 = node1;
			last_verified_n1 = NULL_NODE;
			storage.core_1[node1] = node2;
			storage.SetUsed2(node2);
		}
	};

	template <typename Node1, typename Node2,
		typename Edge1, typename Edge2,
		typename NodeComparisonFunctor = EqualityComparator<Node1, Node2>,
		typename EdgeComparisonFunctor = EqualityComparator<Edge1, Edge2>>
	using VF3ParallelSubState = VF3LightSubState<
		Node1, Node2, Edge1, Edge2, NodeComparisonFunctor, EdgeComparisonFunctor, true>;
}

#endif
