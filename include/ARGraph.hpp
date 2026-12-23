/**
 * @file   ARGraph.hpp
 * @author P. Foggia (pfoggia\@unisa.it)
 * @author V.Carletti (vcarletti\@unisa.it)
 * @date   December, 2014
 * @brief  Definition of a class representing an Attributed Relational Graph (ARG).
 */

#ifndef ARGRAPH_H
#define ARGRAPH_H

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <limits>
#include <map>
#include <set>
#include <vector>

#include <Error.hpp>

namespace vflib
{

	typedef uint32_t nodeID_t; /**<Type for the id of the nodes in the graph */
	const nodeID_t NULL_NODE = (std::numeric_limits<uint32_t>::max)();	/**<Null node value */

	/**
	 * @class Empty
	 * @brief Class for the default empty attribute.
	 * This class should be used for void attributes of nodes or edges.
	 */
	class Empty {
		public:
			friend std::istream& operator>>(std::istream& is, Empty& e)
			{
				return is;
			}

			bool operator== (Empty &e2) {
				return true;
			}

			friend inline bool operator< (const Empty & s1, const Empty & s2)
			{
				return  false;
			}

	};

	/**
	 * @class EqualityComparator
	 * @brief Default Functors for Node/Edge Attributes Equality Test.
	 */
	template<typename T1, typename T2>
	class EqualityComparator
	{
	public:
		bool operator()(T1& a, T2& b)
		{
			return a == b;
		}
	};

	/**
	* @class ARGLoader
	* @brief Abstract class ARGLoader. Allows to construct an ARGraph.
	* @note  The abstract class, ARGLoader, is defined to allow the
	* 	use of different file formats for loading the graphs.\n
	* 	The loader is queried by the ARGraph to acquire the information
	* 	needed for building the graph.\n
	* 	A simple ARGLoader based on iostream.h is provided in argloader.hpp;
	* @see argloader.hpp
	*/
	template<typename Node, typename Edge>
	class ARGLoader
	{
	public:
		virtual ~ARGLoader() {}

		/**
		* @brief Counts the number of loaded nodes
		* @returns Number of loaded nodes.
		*/
		virtual uint32_t NodeCount() const = 0;
		/**
		* @brief Returns the attribute of a given node.
		* @param [in] node Node id.
		* @returns Attribute of the node.
		*/
		virtual Node GetNodeAttr(nodeID_t node) = 0;
		/**
		* @brief Counts the number of edges out going from a given node.
		* @param [in] node Node id.
		* @returns Number of out going edges.
		*/
		virtual uint32_t OutEdgeCount(nodeID_t node) const = 0;
		/**
		* @brief Returns the End node of the i-th edge out going from a given node.
		* @param [in] node Node id.
		* @param [in] i Index of the edge.
		* @param [out] pattr Attribute of the edge.
		* @returns End node id.
		*/
		virtual nodeID_t GetOutEdge(nodeID_t node, uint32_t i, Edge *pattr) = 0;
	};

	/**
	* @class ARGraph
	* @brief This is the real representation of an ARG.
	* @note The graphs, once created, are immutable, in the sense that
	* graph-editing operations are not provided.\n
	* This allows the use of an internal representation particularly
	* suited for efficient graph matching, which is the primary target
	* of this program.
	*
	* Edges and edge attributes (pointers) are stored into sorted
	* vectors associated to each node, and are looked for
	* using binary search.
	*
	* Nodes are identified using the type node_id, which is currently
	* unsigned short; the special value NULL_NODE is used as null
	* value for this type.
	*
	* Bound checks are performed using the assert macro. They can be
	* disabled by ensuring the macro NDEBUG is defined during
	* compilation.
	*
	* Differently from the previous versions  of this library
	* (before version 2.0), there is no more an adjacency matrix to
	* check for the existence of a node.
	* @see argloader.hpp
	* @see argedit.hpp
	*/
	template <typename Node, typename Edge>
	class ARGraph
	{
	public:

		typedef void *param_type;			/**<Type for the generic parameter of the visitor */
		typedef void(*edge_visitor)(ARGraph *g,
			nodeID_t n1, nodeID_t n2, Edge *attr,
			param_type param);					/**<Type for the visitor of edges in the graph */

	private:
		typedef std::vector<nodeID_t> NodeVec;
		typedef std::vector<Edge> EdgeAttrVector;
		typedef std::vector<Node> NodeAttrVector;

		uint32_t n;                               /**<number of nodes  */
		mutable uint32_t n_attr_count;			  /**<number of different node attributes (lazily cached) */
		mutable uint32_t e_attr_count;			  /**<number of different edge attributes (lazily cached) */
		mutable bool n_attr_counted;
		mutable bool e_attr_counted;
		uint32_t e_count;						  /**<number of edges */
		uint32_t e_out_count;					  /**<total number of out edges */
		uint32_t e_in_count;					  /**<total number of in edges */
		uint32_t max_deg_in;                      /**<max in degree over all the nodes*/
		uint32_t max_deg_out;                     /**<max out degree over all the nodes */
		uint32_t max_degree;                      /**<max degree over all the nodes */
		NodeAttrVector attr;                      /**<node attributes  */
		std::vector<uint32_t> in_off;             /**<CSR offsets for 'in' edges (size n + 1) */
		std::vector<uint32_t> out_off;            /**<CSR offsets for 'out' edges (size n + 1) */
		NodeVec in_nbr;                           /**<CSR target/source nodes for 'in' edges */
		NodeVec out_nbr;                          /**<CSR target nodes for 'out' edges */
		EdgeAttrVector in_attr;                   /**<CSR edge attributes for 'in' edges */
		EdgeAttrVector out_attr;                  /**<CSR edge attributes for 'out' edges */

		bool GetNodeIndex(nodeID_t n1, nodeID_t n2, nodeID_t &index) const;
		bool GetInNodeIndex(nodeID_t n1, nodeID_t n2, nodeID_t &index) const;

	public:
		ARGraph(ARGLoader<Node, Edge> *loader);

		uint32_t NodeCount() const;
		uint32_t EdgeCount() const;
		uint32_t InEdgeCount() const;
		uint32_t OutEdgeCount() const;

		Node& GetNodeAttr(nodeID_t i);
		void SetNodeAttr(nodeID_t i, Node &attr);

		bool HasEdge(nodeID_t n1, nodeID_t n2) const;
		bool HasEdge(nodeID_t n1, nodeID_t n2, Edge &pattr) const;
		Edge& GetEdgeAttr(nodeID_t n1, nodeID_t n2);
		void SetEdgeAttr(nodeID_t n1, nodeID_t n2, Edge &attr);

		uint32_t InEdgeCount(nodeID_t node) const;
		uint32_t OutEdgeCount(nodeID_t node) const;
		uint32_t EdgeCount(nodeID_t node) const;
		nodeID_t GetInEdge(nodeID_t node, uint32_t i) const;
		nodeID_t GetInEdge(nodeID_t node, uint32_t i, Edge& pattr) const;
		nodeID_t GetOutEdge(nodeID_t node, uint32_t i) const;
		nodeID_t GetOutEdge(nodeID_t node, uint32_t i, Edge& pattr) const;
		nodeID_t* GetOutEdgeSet(nodeID_t node);
		nodeID_t* GetInEdgeSet(nodeID_t node);

		/**
		* @brief Maximum incoming degree in the graph
		* @returns Maximum in degree
		*/
		uint32_t InMaxDegree() const { return max_deg_in; }
		/**
		* @brief Maximum out going degree in the graph
		* @returns Maximum out degree
		*/
		uint32_t OutMaxDegree() const { return max_deg_out; }
		/**
		* @brief Maximum degree in the graph
		* @returns Maximum degree
		*/
		uint32_t MaxDegree() const { return max_degree; }

		/**
		* @brief Number of different node attibute in the graph
		* @returns Number of different node attibute
		*/
		uint32_t NodeAttrCount() const
		{
			if (!n_attr_counted)
			{
				std::set<Node> seen(attr.begin(), attr.end());
				n_attr_count = static_cast<uint32_t>(seen.size());
				n_attr_counted = true;
			}
			return n_attr_count;
		}

		/**
		* @brief Number of different edge attibute in the graph
		* @returns Number of different edge attibute
		*/
		uint32_t EdgeAttrCount() const
		{
			if (!e_attr_counted)
			{
				std::set<Edge> seen(out_attr.begin(), out_attr.end());
				e_attr_count = static_cast<uint32_t>(seen.size());
				e_attr_counted = true;
			}
			return e_attr_count;
		}

		/**
		* @brief Early-exit check for whether the graph has at least k distinct node attributes.
		*/
		bool HasAtLeastNodeAttrs(uint32_t k) const
		{
			if (k == 0) return true;
			if (k == 1) return !attr.empty();
			if (n_attr_counted) return n_attr_count >= k;
			std::set<Node> seen;
			for (const auto& v : attr)
			{
				seen.insert(v);
				if (seen.size() >= k) return true;
			}
			n_attr_count = static_cast<uint32_t>(seen.size());
			n_attr_counted = true;
			return false;
		}

		/**
		* @brief Early-exit check for whether the graph has at least k distinct edge attributes.
		*/
		bool HasAtLeastEdgeAttrs(uint32_t k) const
		{
			if (k == 0) return true;
			if (k == 1) return !out_attr.empty();
			if (e_attr_counted) return e_attr_count >= k;
			std::set<Edge> seen;
			for (const auto& v : out_attr)
			{
				seen.insert(v);
				if (seen.size() >= k) return true;
			}
			e_attr_count = static_cast<uint32_t>(seen.size());
			e_attr_counted = true;
			return false;
		}

		void VisitInEdges(nodeID_t node, edge_visitor vis, param_type param);
		void VisitOutEdges(nodeID_t node, edge_visitor vis, param_type param);
		void VisitEdges(nodeID_t node, edge_visitor vis, param_type param);
	};

	/**
	* @brief Returns the number of nodes in the graph
	* @returns Number of nodes
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::NodeCount() const
	{
		return n;
	}

	/**
	* @brief Returns the number of edge in the graph
	* @returns Number of edge
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::EdgeCount() const
	{
		return e_count;
	}

		/**
	* @brief Returns the number of in edges in the graph
	* @returns Number of in edges
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::InEdgeCount() const
	{
		return e_in_count;
	}

		/**
	* @brief Returns the number of out edges in the graph
	* @returns Number of out edges
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::OutEdgeCount() const
	{
		return e_out_count;
	}

	/**
	* @brief Return the attribute of a given node.
	* @param [in] id Node id.
	* @returns Attribute of the node.
	*/
	template <typename Node, typename Edge>
	inline Node& ARGraph<Node, Edge>::GetNodeAttr(nodeID_t id)
	{
		assert(id < n);
		return attr[id];
	}

	/**
	* @brief Check the presence of an edge.
	* @param [in] n1 Start node id.
	* @param [in] n2 End node id.
	* @retval TRUE If the edge exists.
	* @retval FALSE If the edge doesn't exist.
	*/
	template <typename Node, typename Edge>
	inline bool ARGraph<Node, Edge>::HasEdge(nodeID_t n1, nodeID_t n2) const
	{
		nodeID_t index;
		return GetNodeIndex(n1, n2, index);
	}

	/**
	* @brief Gets the index of node n2 in the neighboors set of n1.
	* @param [in] n1 First node id.
	* @param [in] n2 Second node id.
	* @param [out] index Index of the node n2 in the neighboors set of n1.
	* @retval TRUE If the the nodes n2 is a neighboor of n1.
	* @retval FALSE If the the nodes n2 isn't a neighboor of n1.
	*/
	template <typename Node, typename Edge>
	inline bool ARGraph<Node, Edge>::GetNodeIndex(nodeID_t n1, nodeID_t n2, nodeID_t &index) const
	{
		assert(n1 < n);
		assert(n2 < n);

		const uint32_t start = out_off[n1];
		const uint32_t len = out_off[n1 + 1] - start;
		if (len == 0)
			return false;
		const nodeID_t* base = out_nbr.data() + start;

		// Fast linear scan for small adjacency lists
		if (len <= 16)
		{
			for (uint32_t i = 0; i < len; ++i)
			{
				if (base[i] >= n2)
				{
					if (base[i] == n2)
					{
						index = i;
						return true;
					}
					return false;
				}
			}
			return false;
		}

		// Branchless lower_bound binary search
		uint32_t lo = 0;
		uint32_t rem = len;
		while (rem > 1)
		{
			uint32_t half = rem >> 1;
			lo += (base[lo + half] <= n2) ? half : 0;
			rem -= half;
		}
		if (base[lo] == n2)
		{
			index = lo;
			return true;
		}
		return false;
	}

	template <typename Node, typename Edge>
	inline bool ARGraph<Node, Edge>::GetInNodeIndex(nodeID_t n1, nodeID_t n2, nodeID_t &index) const
	{
		assert(n1 < n);
		assert(n2 < n);

		const uint32_t start = in_off[n2];
		const uint32_t len = in_off[n2 + 1] - start;
		if (len == 0)
			return false;
		const nodeID_t* base = in_nbr.data() + start;

		uint32_t lo = 0;
		uint32_t rem = len;
		while (rem > 1)
		{
			uint32_t half = rem >> 1;
			lo += (base[lo + half] <= n1) ? half : 0;
			rem -= half;
		}
		if (base[lo] == n1)
		{
			index = lo;
			return true;
		}
		return false;
	}

	/**
	* @brief Gets the attribute of an edge.
	* @note The method assumes that the edge exists.
	* @param [in] n1 Start node id.
	* @param [in] n2 End node id.
	* @returns the attribute of the edge.
	*/
	template <typename Node, typename Edge>
	inline Edge& ARGraph<Node, Edge>::GetEdgeAttr(nodeID_t n1, nodeID_t n2)
	{
		nodeID_t index;
		assert(GetNodeIndex(n1, n2, index) == true);
		return out_attr[out_off[n1] + index];
	}

	/**
	* @brief Returns the number of edges going into a node.
	* @param [in] node Node id.
	* @returns Number of edges going into a node.
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::InEdgeCount(nodeID_t node) const
	{
		assert(node < n);
		return in_off[node + 1] - in_off[node];
	}


	/**
	* @brief Returns the number of edges departing from a node.
	* @param [in] node Node id.
	* @returns Number of edges departing from a node.
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::OutEdgeCount(nodeID_t node) const
	{
		assert(node < n);
		return out_off[node + 1] - out_off[node];
	}

	/**
	* @brief Returns the full valence (in and out) of a node.
	* @param [in] node Node id.
	* @returns Number of edges of a node.
	*/
	template <typename Node, typename Edge>
	inline uint32_t ARGraph<Node, Edge>::EdgeCount(nodeID_t node) const
	{
		assert(node < n);
		return (in_off[node + 1] - in_off[node]) + (out_off[node + 1] - out_off[node]);
	}

	/**
	* @brief Gets the other end of an edge entering a node.
	* @param [in] node Node id.
	* @param [in] i Index of the neighboor of the node.
	* @returns Other end of the edge.
	*/
	template <typename Node, typename Edge>
	inline nodeID_t ARGraph<Node, Edge>::GetInEdge(nodeID_t node, uint32_t i) const
	{
		assert(node < n);
		assert(i < InEdgeCount(node));
		return in_nbr[in_off[node] + i];
	}

	/**
	* @brief Gets the other end of an edge entering a node and its attribute.
	* @param [in] node Node id.
	* @param [in] i Index of the neighboor of the node.
	* @param [out] pattr Attribute of the edge.
	* @returns Other end of the edge.
	*/
	template <typename Node, typename Edge>
	inline nodeID_t ARGraph<Node, Edge>::GetInEdge(nodeID_t node, uint32_t i,
		Edge& pattr) const
	{
		assert(node < n);
		assert(i < InEdgeCount(node));
		const uint32_t pos = in_off[node] + i;
		pattr = in_attr[pos];
		return in_nbr[pos];
	}

	/**
	* @brief Gets the other end of an edge leaving a node.
	* @param [in] node Node id.
	* @param [in] i Index of the neighboor of the node.
	* @returns Other end of the edge.
	*/
	template <typename Node, typename Edge>
	inline nodeID_t ARGraph<Node, Edge>::GetOutEdge(nodeID_t node, uint32_t i) const
	{
		assert(node < n);
		assert(i < OutEdgeCount(node));
		return out_nbr[out_off[node] + i];
	}

	/**
	* @brief Gets the other end of an edge leaving a node and its attribute.
	* @param [in] node Node id.
	* @param [in] i Index of the neighboor of the node.
	* @param [out] pattr Attribute of the edge.
	* @returns Other end of the edge.
	*/
	template <typename Node, typename Edge>
	inline nodeID_t ARGraph<Node, Edge>::GetOutEdge(nodeID_t node, uint32_t i,
		Edge& pattr) const
	{
		assert(node < n);
		assert(i < OutEdgeCount(node));
		const uint32_t pos = out_off[node] + i;
		pattr = out_attr[pos];
		return out_nbr[pos];
	}

	/**
	* @brief Change the attribute of a node.
	* @param [in] i Node id.
	* @param [int] new_attr Attribute of the node.
	*/
	template <typename Node, typename Edge>
	void ARGraph<Node, Edge>::SetNodeAttr(nodeID_t i, Node &new_attr)
	{
		assert(i < n);
		attr[i] = new_attr;
		n_attr_counted = false;
	}

	/**
	 * @brief Gets the set of out edges
	 * @param [in] node Node id.
	 * @returns Set of out edges
	 */
	template <typename Node, typename Edge>
	inline nodeID_t* ARGraph<Node, Edge>::GetOutEdgeSet(nodeID_t node)
	{
		return out_nbr.empty() ? nullptr : (out_nbr.data() + out_off[node]);
	}

	/**
	 * @brief Gets the set of in edges
	 * @param [in] node Node id.
	 * @returns Set of in edges
	 */
	template <typename Node, typename Edge>
	inline nodeID_t* ARGraph<Node, Edge>::GetInEdgeSet(nodeID_t node)
	{
		return in_nbr.empty() ? nullptr : (in_nbr.data() + in_off[node]);
	}

	/**
	* @brief Checks the existence of an edge, and returns its attribute.
	* @note The method uses binary search.
	* @param [in] n1 Start node id.
	* @param [in] n2 End node id.
	* @param [out] pattr Attribute of the edge.
	* @retval TRUE If the edge exists.
	* @retval FALSE If the edge doesn't exist.
	*/
	template <typename Node, typename Edge>
	inline bool ARGraph<Node, Edge>::HasEdge(nodeID_t n1, nodeID_t n2, Edge &pattr) const
	{
		nodeID_t index;
		if (GetNodeIndex(n1, n2, index)) {
			pattr = out_attr[out_off[n1] + index];
			return true;
		}
		return false;
	}

	/**
	* @brief Change the attribute of an edge.
	* @param [in] n1 Start node id.
	* @param [in] n2 End node id.
	* @param [in] new_attr Attribute of the edge.
	*/
	template <typename Node, typename Edge>
	void  ARGraph<Node, Edge>::SetEdgeAttr(nodeID_t n1, nodeID_t n2, Edge& new_attr)
	{
		uint32_t c;
		assert(n1 < n);
		assert(n2 < n);

		if (GetNodeIndex(n1, n2, c))
			out_attr[out_off[n1] + c] = new_attr;

		if (GetInNodeIndex(n1, n2, c))
			in_attr[in_off[n2] + c] = new_attr;

		e_attr_counted = false;
	}

	/**
	* @brief Applies the visitor to all the in edges of the node.
	* @param [in] node Node id.
	* @param [in] vis Edge Visitor.
	* @param [in] param Generic param for the visitor.
	*/
	template <typename Node, typename Edge>
	void ARGraph<Node, Edge>::VisitInEdges(nodeID_t node, edge_visitor vis,
		param_type param)
	{
		assert(node < n);
		const uint32_t start = in_off[node];
		const uint32_t end = in_off[node + 1];
		for (uint32_t pos = start; pos < end; ++pos)
			vis(this, in_nbr[pos], node, in_attr[pos], param);
	}

	/**
	* @brief Applies the visitor to all the out edges of the node.
	* @param [in] node Node id.
	* @param [in] vis Edge Visitor.
	* @param [in] param Generic param for the visitor.
	*/
	template <typename Node, typename Edge>
	void ARGraph<Node, Edge>::VisitOutEdges(nodeID_t node, edge_visitor vis,
		param_type param)
	{
		assert(node < n);
		const uint32_t start = out_off[node];
		const uint32_t end = out_off[node + 1];
		for (uint32_t pos = start; pos < end; ++pos)
			vis(this, node, out_nbr[pos], out_attr[pos], param);
	}

	/**
	* @brief Applies the visitor to all the edges of the node.
	* @param [in] node Node id.
	* @param [in] vis Edge Visitor.
	* @param [in] param Generic param for the visitor.
	*/
	template <typename Node, typename Edge>
	void ARGraph<Node, Edge>::VisitEdges(nodeID_t node, edge_visitor vis, param_type param)
	{
		VisitInEdges(node, vis, param);
		VisitOutEdges(node, vis, param);
	}

	/**
	* @brief Constructs the graph from a loader using flat CSR and O(N+E) counting-sort transpose.
	* @param loader ARGLoader
	*/
	template <typename Node, typename Edge>
	ARGraph<Node, Edge>::ARGraph(ARGLoader<Node, Edge> *loader)
	{
		n = loader->NodeCount();
		attr.resize(n);
		out_off.assign(n + 1, 0);
		in_off.assign(n + 1, 0);

		e_count = 0;
		e_out_count = 0;
		e_in_count = 0;
		n_attr_count = 0;
		e_attr_count = 0;
		n_attr_counted = false;
		e_attr_counted = false;
		max_deg_in = max_deg_out = max_degree = 0;

		// Pass 1: node attributes
		for (uint32_t i = 0; i < n; ++i)
		{
			attr[i] = loader->GetNodeAttr(i);
		}

		// Pass 2: out-degrees & CSR offsets
		for (uint32_t i = 0; i < n; ++i)
		{
			uint32_t k = loader->OutEdgeCount(i);
			out_off[i + 1] = out_off[i] + k;
			if (k > max_deg_out)
				max_deg_out = k;
		}
		e_out_count = out_off[n];
		out_nbr.resize(e_out_count);
		out_attr.resize(e_out_count);

		// Pass 3: populate out CSR and count in-degrees
		std::vector<uint32_t> in_deg(n, 0);
		for (uint32_t i = 0; i < n; ++i)
		{
			const uint32_t start = out_off[i];
			const uint32_t k = out_off[i + 1] - start;
			for (uint32_t j = 0; j < k; ++j)
			{
				Edge eattr;
				nodeID_t n2 = loader->GetOutEdge(i, j, &eattr);
				out_nbr[start + j] = n2;
				out_attr[start + j] = eattr;
				in_deg[n2]++;
			}
		}

		// Pass 4: build in CSR offsets and transpose in O(N + E)
		// Because i increases strictly from 0..n-1, each in_nbr slice is automatically sorted!
		for (uint32_t i = 0; i < n; ++i)
		{
			uint32_t k = in_deg[i];
			in_off[i + 1] = in_off[i] + k;
			if (k > max_deg_in)
				max_deg_in = k;
		}
		e_in_count = in_off[n];
		in_nbr.resize(e_in_count);
		in_attr.resize(e_in_count);

		std::vector<uint32_t> cursor = in_off;
		for (uint32_t i = 0; i < n; ++i)
		{
			const uint32_t start = out_off[i];
			const uint32_t end = out_off[i + 1];
			for (uint32_t pos = start; pos < end; ++pos)
			{
				nodeID_t n2 = out_nbr[pos];
				uint32_t dst_pos = cursor[n2]++;
				in_nbr[dst_pos] = i;
				in_attr[dst_pos] = out_attr[pos];
			}
		}

		for (uint32_t i = 0; i < n; ++i)
		{
			uint32_t count = (in_off[i + 1] - in_off[i]) + (out_off[i + 1] - out_off[i]);
			e_count += count;
			if (count > max_degree)
				max_degree = count;
		}
	}

}
#endif
/* defined ARGRAPH_H */


