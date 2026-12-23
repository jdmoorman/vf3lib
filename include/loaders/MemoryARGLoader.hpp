/**
 * @file MemoryARGLoader.hpp
 * @brief Zero-copy/in-memory O(N + E log d) ARGLoader backed by std::vector.
 *
 * Designed for programmatic C++ and WebAssembly callers that already hold
 * graph data in memory as flat node-label and edge arrays.
 */

#ifndef MEMORY_ARG_LOADER_HPP
#define MEMORY_ARG_LOADER_HPP

#include <algorithm>
#include <cassert>
#include <utility>
#include <vector>

#include "ARGraph.hpp"
#include "Error.hpp"

namespace vflib
{

template <typename Node, typename Edge>
class MemoryARGLoader : public ARGLoader<Node, Edge>
{
public:
    MemoryARGLoader(
        const std::vector<Node>& node_labels,
        const std::vector<nodeID_t>& edge_src,
        const std::vector<nodeID_t>& edge_dst,
        const std::vector<Edge>& edge_labels,
        bool undirected = false,
        bool ignore_self_loops = true)
        : nodes_(node_labels), adj_(node_labels.size())
    {
        if (edge_src.size() != edge_dst.size() || edge_src.size() != edge_labels.size())
        {
            error("MemoryARGLoader: edge_src, edge_dst, and edge_labels must have equal length");
        }

        const uint32_t n = static_cast<uint32_t>(nodes_.size());
        for (size_t i = 0; i < edge_src.size(); ++i)
        {
            nodeID_t u = edge_src[i];
            nodeID_t v = edge_dst[i];
            if (u >= n || v >= n)
            {
                error("MemoryARGLoader: edge endpoint out of range (%u -> %u, N=%u)",
                      static_cast<unsigned>(u), static_cast<unsigned>(v), static_cast<unsigned>(n));
            }
            if (u == v)
            {
                if (ignore_self_loops)
                    continue;
                error("MemoryARGLoader: self-loop on node %u is not supported by VF3", static_cast<unsigned>(u));
            }
            adj_[u].emplace_back(v, edge_labels[i]);
            if (undirected)
            {
                adj_[v].emplace_back(u, edge_labels[i]);
            }
        }

        // ARGraph requires outgoing neighbors to be sorted and unique (binary search in HasEdge)
        for (uint32_t u = 0; u < n; ++u)
        {
            auto& nbrs = adj_[u];
            if (nbrs.size() > 1)
            {
                std::sort(nbrs.begin(), nbrs.end(),
                          [](const std::pair<nodeID_t, Edge>& a, const std::pair<nodeID_t, Edge>& b) {
                              return a.first < b.first;
                          });
                nbrs.erase(std::unique(nbrs.begin(), nbrs.end(),
                                       [](const std::pair<nodeID_t, Edge>& a, const std::pair<nodeID_t, Edge>& b) {
                                           return a.first == b.first;
                                       }),
                           nbrs.end());
            }
        }
    }

    MemoryARGLoader(
        const std::vector<Node>& node_labels,
        const std::vector<nodeID_t>& edge_src,
        const std::vector<nodeID_t>& edge_dst)
        : MemoryARGLoader(node_labels, edge_src, edge_dst,
                          std::vector<Edge>(edge_src.size(), Edge{}),
                          false, true)
    {
    }

    uint32_t NodeCount() const override
    {
        return static_cast<uint32_t>(nodes_.size());
    }

    Node GetNodeAttr(nodeID_t node) override
    {
        assert(node < nodes_.size());
        return nodes_[node];
    }

    uint32_t OutEdgeCount(nodeID_t node) const override
    {
        assert(node < adj_.size());
        return static_cast<uint32_t>(adj_[node].size());
    }

    nodeID_t GetOutEdge(nodeID_t node, uint32_t i, Edge* pattr) override
    {
        assert(node < adj_.size());
        assert(i < adj_[node].size());
        if (pattr != nullptr)
        {
            *pattr = adj_[node][i].second;
        }
        return adj_[node][i].first;
    }

private:
    std::vector<Node> nodes_;
    std::vector<std::vector<std::pair<nodeID_t, Edge>>> adj_;
};

} // namespace vflib

#endif // MEMORY_ARG_LOADER_HPP
