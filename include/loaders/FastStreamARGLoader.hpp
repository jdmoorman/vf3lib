#ifndef FASTSTREAMARGLOADER_HPP
#define FASTSTREAMARGLOADER_HPP

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <Error.hpp>
#include "ARGraph.hpp"

namespace vflib {

template <typename Node, typename Edge>
class FastStreamARGLoader : public ARGLoader<Node, Edge> {
    public:
        FastStreamARGLoader(std::istream &in, bool undirected = false);
        uint32_t NodeCount() const override { return node_count; }
        Node GetNodeAttr(nodeID_t node) override { return nodes[node]; }
        uint32_t OutEdgeCount(nodeID_t node) const override { return edges_off[node + 1] - edges_off[node]; }
        nodeID_t GetOutEdge(nodeID_t node, uint32_t i, Edge *pattr) override {
            assert(i < OutEdgeCount(node));
            uint32_t pos = edges_off[node] + i;
            *pattr = edges_attr[pos];
            return edges_nbr[pos];
        }

    private:
        struct BufReader {
            std::streambuf* sb;
            std::vector<char> buf;
            size_t pos = 0, len = 0;

            explicit BufReader(std::istream& in) : sb(in.rdbuf()), buf(1 << 16) {}

            inline bool refill() {
                std::streamsize n = sb->sgetn(buf.data(), static_cast<std::streamsize>(buf.size()));
                if (n <= 0) return false;
                pos = 0;
                len = static_cast<size_t>(n);
                return true;
            }

            inline int nextChar() {
                if (pos >= len && !refill()) return -1;
                return static_cast<unsigned char>(buf[pos++]);
            }

            inline int peekChar() {
                if (pos >= len && !refill()) return -1;
                return static_cast<unsigned char>(buf[pos]);
            }

            inline void skipCommentLines() {
                while (peekChar() == '#') {
                    int c = nextChar();
                    while (c >= 0 && c != '\n') c = nextChar();
                    if (c < 0) error("End of file or reading error");
                }
            }

            inline bool readUInt32(uint32_t& out) {
                int c = nextChar();
                while (c >= 0 && c <= ' ') c = nextChar();
                if (c < '0' || c > '9') return false;
                uint32_t v = 0;
                while (c >= '0' && c <= '9') {
                    v = v * 10u + static_cast<uint32_t>(c - '0');
                    c = nextChar();
                }
                out = v;
                return true;
            }

            template <typename T>
            inline void readAttr(T& out, std::string& scratch) {
                if constexpr (std::is_same_v<T, Empty>) {
                    (void)out;
                } else if constexpr (std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, char>) {
                    int c = nextChar();
                    while (c >= 0 && c <= ' ') c = nextChar();
                    bool neg = false;
                    if constexpr (std::is_signed_v<T>) {
                        if (c == '-') { neg = true; c = nextChar(); }
                        else if (c == '+') { c = nextChar(); }
                    }
                    uint64_t v = 0;
                    while (c >= '0' && c <= '9') {
                        v = v * 10u + static_cast<uint64_t>(c - '0');
                        c = nextChar();
                    }
                    if constexpr (std::is_signed_v<T>) {
                        out = neg ? static_cast<T>(-static_cast<int64_t>(v)) : static_cast<T>(v);
                    } else {
                        out = static_cast<T>(v);
                    }
                } else {
                    int c = nextChar();
                    while (c >= 0 && c <= ' ') c = nextChar();
                    scratch.clear();
                    while (c > ' ') {
                        scratch.push_back(static_cast<char>(c));
                        c = nextChar();
                    }
                    std::istringstream iss(scratch);
                    iss >> out;
                }
            }
        };

        uint32_t node_count = 0;
        std::vector<Node> nodes;
        std::vector<uint32_t> edges_off;
        std::vector<nodeID_t> edges_nbr;
        std::vector<Edge> edges_attr;
};

template <typename Node, typename Edge>
FastStreamARGLoader<Node, Edge>::FastStreamARGLoader(std::istream &in, bool undirected) {
    if (!in.good())
        error("End of file or reading error");

    BufReader rd(in);
    rd.skipCommentLines();

    if (!rd.readUInt32(node_count))
        error("End of file or reading error");
    nodes.resize(node_count);

    std::string scratch;
    for (nodeID_t i = 0; i < node_count; ++i) {
        nodeID_t n1 = 0;
        if (!rd.readUInt32(n1))
            error("Error in file format reading node %u", (unsigned)i);
        rd.readAttr(nodes[i], scratch);
        if (n1 != i)
            error("Error in file format reading node %u (expected %u)", (unsigned)n1, (unsigned)i);
    }

    if (!undirected) {
        edges_off.resize(node_count + 1, 0);
        std::vector<std::pair<nodeID_t, Edge>> row;
        for (nodeID_t i = 0; i < node_count; ++i) {
            uint32_t edge_count = 0;
            if (!rd.readUInt32(edge_count))
                error("Error in file format reading edge count for node %u", (unsigned)i);
            row.clear();
            row.reserve(edge_count);
            bool strictly_sorted = true;
            nodeID_t prev = 0;
            for (uint32_t j = 0; j < edge_count; ++j) {
                nodeID_t n1 = 0, n2 = 0;
                if (!rd.readUInt32(n1) || !rd.readUInt32(n2))
                    error("Error in file format reading edge for node %u", (unsigned)i);
                if (n1 != i || n2 >= node_count || n1 == n2)
                    error("Error in file format reading edge (%u, %u)", (unsigned)n1, (unsigned)n2);
                Edge eattr{};
                rd.readAttr(eattr, scratch);
                if (j > 0 && n2 <= prev) strictly_sorted = false;
                prev = n2;
                row.emplace_back(n2, std::move(eattr));
            }
            if (!strictly_sorted && row.size() > 1) {
                std::stable_sort(row.begin(), row.end(),
                    [](const auto& a, const auto& b) { return a.first < b.first; });
                size_t w = 0;
                for (size_t r = 0; r < row.size(); ++r) {
                    if (w > 0 && row[w - 1].first == row[r].first)
                        row[w - 1].second = std::move(row[r].second);
                    else
                        row[w++] = std::move(row[r]);
                }
                row.resize(w);
            }
            for (auto& pr : row) {
                edges_nbr.push_back(pr.first);
                edges_attr.push_back(std::move(pr.second));
            }
            edges_off[i + 1] = static_cast<uint32_t>(edges_nbr.size());
        }
    } else {
        struct RawEdge { nodeID_t u, v; Edge attr; };
        std::vector<RawEdge> raw;
        std::vector<uint32_t> deg(node_count, 0);
        for (nodeID_t i = 0; i < node_count; ++i) {
            uint32_t edge_count = 0;
            if (!rd.readUInt32(edge_count))
                error("Error in file format reading edge count for node %u", (unsigned)i);
            for (uint32_t j = 0; j < edge_count; ++j) {
                nodeID_t n1 = 0, n2 = 0;
                if (!rd.readUInt32(n1) || !rd.readUInt32(n2))
                    error("Error in file format reading edge for node %u", (unsigned)i);
                if (n1 != i || n2 >= node_count || n1 == n2)
                    error("Error in file format reading edge (%u, %u)", (unsigned)n1, (unsigned)n2);
                Edge eattr{};
                rd.readAttr(eattr, scratch);
                raw.push_back({n1, n2, eattr});
                raw.push_back({n2, n1, std::move(eattr)});
                deg[n1]++;
                deg[n2]++;
            }
        }
        std::vector<uint32_t> off(node_count + 1, 0);
        for (nodeID_t i = 0; i < node_count; ++i) off[i + 1] = off[i] + deg[i];
        std::vector<std::pair<nodeID_t, Edge>> bucket(off[node_count]);
        std::vector<uint32_t> cur = off;
        for (auto& e : raw) bucket[cur[e.u]++] = {e.v, std::move(e.attr)};
        raw.clear();
        raw.shrink_to_fit();

        edges_off.resize(node_count + 1, 0);
        edges_nbr.reserve(bucket.size());
        edges_attr.reserve(bucket.size());
        for (nodeID_t i = 0; i < node_count; ++i) {
            uint32_t s = off[i], e = off[i + 1];
            if (e > s + 1) {
                std::stable_sort(bucket.data() + s, bucket.data() + e,
                    [](const auto& a, const auto& b) { return a.first < b.first; });
            }
            for (uint32_t p = s; p < e; ++p) {
                if (edges_nbr.size() > edges_off[i] && edges_nbr.back() == bucket[p].first) {
                    edges_attr.back() = std::move(bucket[p].second);
                } else {
                    edges_nbr.push_back(bucket[p].first);
                    edges_attr.push_back(std::move(bucket[p].second));
                }
            }
            edges_off[i + 1] = static_cast<uint32_t>(edges_nbr.size());
        }
    }
}

} // namespace vflib

#endif
