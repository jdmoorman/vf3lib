#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include "ARGraph.hpp"
#include "CandidateValidator.hpp"
#include "FastCheck.hpp"
#include "MatchingEngine.hpp"
#include "NodeClassifier.hpp"
#include "NodeCoverMatcher.hpp"
#include "ProbabilityStrategy.hpp"
#include "SymmetryBreaker.hpp"
#include "VF3LightSubState.hpp"
#include "VF3NodeSorter.hpp"
#include "VF3SubState.hpp"
#include "loaders/MemoryARGLoader.hpp"

using namespace emscripten;
using namespace vflib;

namespace {

using NodeLabel = int32_t;
using EdgeLabel = int32_t;

struct TraceStep {
    uint8_t action; // 0 = try, 1 = feasible/add, 2 = prune, 3 = goal, 4 = dead
    uint32_t depth;
    uint32_t patternNode;
    uint32_t targetNode;
};

struct SearchLimits {
    size_t maxSolutions = 1000;
    double timeoutMs = 5000.0;
    bool recordTrace = false;
    size_t maxTraceSteps = 2000;
};

struct SearchOutcome {
    std::vector<std::vector<uint32_t>> solutions; // each solution[p] = target node mapped to pattern node p
    size_t totalFound = 0;
    size_t statesVisited = 0;
    double autSize = 1.0;
    bool truncated = false;
    bool timedOut = false;
    bool fastCheckPassed = true;
    double elapsedMs = 0.0;
    std::vector<uint32_t> patternOrder;
    std::vector<TraceStep> trace;
    bool traceTruncated = false;
};

template <typename VFState>
class BoundedMatcher {
public:
    BoundedMatcher(const SearchLimits& limits, SearchOutcome& out)
        : limits_(limits), out_(out), start_(std::chrono::steady_clock::now()) {}

    void run(VFState& root, uint32_t patternNodes) {
        patternNodes_ = patternNodes;
        dfs(root, 0);
    }

private:
    bool checkTimeout() {
        if (limits_.timeoutMs <= 0.0) return false;
        if ((++tick_ & 0xFFu) != 0) return false;
        auto now = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(now - start_).count();
        if (ms >= limits_.timeoutMs) {
            out_.timedOut = true;
            return true;
        }
        return false;
    }

    void pushTrace(uint8_t action, uint32_t depth, uint32_t p, uint32_t t) {
        if (!limits_.recordTrace) return;
        if (out_.trace.size() >= limits_.maxTraceSteps) {
            out_.traceTruncated = true;
            return;
        }
        out_.trace.push_back(TraceStep{action, depth, p, t});
    }

    bool dfs(VFState& s, uint32_t depth) {
        out_.statesVisited++;
        if (checkTimeout()) return true;

        if (s.IsGoal()) {
            out_.totalFound++;
            MatchingSolution core;
            s.GetCoreSet(core);
            std::vector<uint32_t> mapping(patternNodes_, NULL_NODE);
            for (const auto& kv : core) {
                if (kv.first < patternNodes_) mapping[kv.first] = kv.second;
            }
            out_.solutions.push_back(std::move(mapping));
            pushTrace(3, depth, NULL_NODE, NULL_NODE);
            if (limits_.maxSolutions > 0 && out_.totalFound >= limits_.maxSolutions) {
                out_.truncated = true;
                return true;
            }
            return false;
        }

        if (s.IsDead()) {
            pushTrace(4, depth, NULL_NODE, NULL_NODE);
            return false;
        }

        nodeID_t n1 = NULL_NODE, n2 = NULL_NODE;
        while (s.NextPair(&n1, &n2, n1, n2)) {
            if (checkTimeout()) return true;
            pushTrace(0, depth, n1, n2);
            if (s.IsFeasiblePair(n1, n2)) {
                pushTrace(1, depth, n1, n2);
                VFState s1(s);
                s1.AddPair(n1, n2);
                if (dfs(s1, depth + 1)) {
                    return true;
                }
            } else {
                pushTrace(2, depth, n1, n2);
            }
        }
        return false;
    }

    SearchLimits limits_;
    SearchOutcome& out_;
    std::chrono::steady_clock::time_point start_;
    uint32_t patternNodes_ = 0;
    uint32_t tick_ = 0;
};

template <typename T>
std::vector<T> jsArrayToVector(const val& arr) {
    return convertJSArrayToNumberVector<T>(arr);
}

ARGraph<NodeLabel, EdgeLabel> buildGraph(const val& graphObj, bool undirected,
                                         bool useEdgeLabels, bool allowSelfLoops) {
    uint32_t numNodes = graphObj["numNodes"].as<uint32_t>();
    std::vector<NodeLabel> nodeLabels;
    if (!graphObj["nodeLabels"].isUndefined() && !graphObj["nodeLabels"].isNull()) {
        nodeLabels = jsArrayToVector<NodeLabel>(graphObj["nodeLabels"]);
        if (nodeLabels.size() != numNodes) {
            error("nodeLabels length (%zu) does not match numNodes (%u)", nodeLabels.size(), numNodes);
        }
    } else {
        nodeLabels.assign(numNodes, 0);
    }

    std::vector<nodeID_t> src = jsArrayToVector<nodeID_t>(graphObj["edgeSrc"]);
    std::vector<nodeID_t> dst = jsArrayToVector<nodeID_t>(graphObj["edgeDst"]);
    std::vector<EdgeLabel> edgeLabels;
    if (useEdgeLabels && !graphObj["edgeLabels"].isUndefined() && !graphObj["edgeLabels"].isNull()) {
        edgeLabels = jsArrayToVector<EdgeLabel>(graphObj["edgeLabels"]);
    } else {
        edgeLabels.assign(src.size(), 0);
    }

    MemoryARGLoader<NodeLabel, EdgeLabel> loader(
        nodeLabels, src, dst, edgeLabels, undirected, !allowSelfLoops);
    return ARGraph<NodeLabel, EdgeLabel>(&loader);
}

val solveSubgraph(const val& patternObj, const val& targetObj, const val& optionsObj) {
    auto t0 = std::chrono::steady_clock::now();

    std::string algorithm = "vf3";
    bool induced = true;
    bool undirected = false;
    bool useEdgeLabels = true;
    bool allowSelfLoops = false;
    bool symmetryBreaking = false;
    SearchLimits limits;

    if (!optionsObj.isUndefined() && !optionsObj.isNull()) {
        if (!optionsObj["algorithm"].isUndefined()) algorithm = optionsObj["algorithm"].as<std::string>();
        if (!optionsObj["induced"].isUndefined()) induced = optionsObj["induced"].as<bool>();
        if (!optionsObj["undirected"].isUndefined()) undirected = optionsObj["undirected"].as<bool>();
        if (!optionsObj["useEdgeLabels"].isUndefined()) useEdgeLabels = optionsObj["useEdgeLabels"].as<bool>();
        if (!optionsObj["allowSelfLoops"].isUndefined()) allowSelfLoops = optionsObj["allowSelfLoops"].as<bool>();
        if (!optionsObj["symmetryBreaking"].isUndefined()) symmetryBreaking = optionsObj["symmetryBreaking"].as<bool>();
        if (!optionsObj["maxSolutions"].isUndefined()) limits.maxSolutions = optionsObj["maxSolutions"].as<size_t>();
        if (!optionsObj["timeoutMs"].isUndefined()) limits.timeoutMs = optionsObj["timeoutMs"].as<double>();
        if (!optionsObj["recordTrace"].isUndefined()) limits.recordTrace = optionsObj["recordTrace"].as<bool>();
        if (!optionsObj["maxTraceSteps"].isUndefined()) limits.maxTraceSteps = optionsObj["maxTraceSteps"].as<size_t>();
    }

    ARGraph<NodeLabel, EdgeLabel> patt = buildGraph(patternObj, undirected, useEdgeLabels, allowSelfLoops);
    ARGraph<NodeLabel, EdgeLabel> targ = buildGraph(targetObj, undirected, useEdgeLabels, allowSelfLoops);

    SearchOutcome out;
    if (patt.NodeCount() == 0) {
        out.fastCheckPassed = false;
    } else {
        FastCheck<NodeLabel, NodeLabel, EdgeLabel, EdgeLabel> check(&patt, &targ);
        out.fastCheckPassed = check.CheckSubgraphIsomorphism();
        if (out.fastCheckPassed) {
            NodeClassifier<NodeLabel, EdgeLabel> targClassifier(&targ);
            NodeClassifier<NodeLabel, EdgeLabel> pattClassifier(&patt, targClassifier);
            std::vector<uint32_t> classPatt = pattClassifier.GetClasses();
            std::vector<uint32_t> classTarg = targClassifier.GetClasses();
            uint32_t classesCount = pattClassifier.CountClasses();

            VF3NodeSorter<NodeLabel, EdgeLabel, SubIsoNodeProbability<NodeLabel, EdgeLabel>> sorter(&targ);
            std::vector<nodeID_t> sorted = sorter.SortNodes(&patt);
            out.patternOrder.assign(sorted.begin(), sorted.end());

            bool edgeInduced = !induced;
            if (algorithm == "vf3l" || symmetryBreaking) {
                SymmetryConstraints sym;
                const std::vector<std::vector<nodeID_t>>* symPtr = nullptr;
                if (symmetryBreaking) {
                    sym = ComputeSymmetryConstraints(&patt, sorted);
                    out.autSize = sym.aut_size_approx;
                    if (sym.has_constraints) symPtr = &sym.sym_lt;
                }
                using StateL = VF3LightSubState<NodeLabel, NodeLabel, EdgeLabel, EdgeLabel>;
                StateL s0(&patt, &targ, classPatt.data(), classTarg.data(), classesCount,
                          sorted.data(), edgeInduced, symPtr);
                BoundedMatcher<StateL> matcher(limits, out);
                matcher.run(s0, patt.NodeCount());
            } else {
                using StateF = VF3SubState<NodeLabel, NodeLabel, EdgeLabel, EdgeLabel>;
                StateF s0(&patt, &targ, classPatt.data(), classTarg.data(), classesCount, sorted.data(), edgeInduced);
                BoundedMatcher<StateF> matcher(limits, out);
                matcher.run(s0, patt.NodeCount());
            }
        }
    }

    auto t1 = std::chrono::steady_clock::now();
    out.elapsedMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

    val res = val::object();
    res.set("count", static_cast<double>(out.totalFound));
    res.set("autSize", out.autSize);
    res.set("statesVisited", static_cast<double>(out.statesVisited));
    res.set("truncated", out.truncated);
    res.set("timedOut", out.timedOut);
    res.set("fastCheckPassed", out.fastCheckPassed);
    res.set("elapsedMs", out.elapsedMs);

    val jsOrder = val::array();
    for (size_t i = 0; i < out.patternOrder.size(); ++i) {
        jsOrder.set(i, out.patternOrder[i]);
    }
    res.set("patternOrder", jsOrder);

    val jsSols = val::array();
    for (size_t i = 0; i < out.solutions.size(); ++i) {
        val m = val::array();
        for (size_t j = 0; j < out.solutions[i].size(); ++j) {
            m.set(j, out.solutions[i][j]);
        }
        jsSols.set(i, m);
    }
    res.set("solutions", jsSols);

    if (limits.recordTrace) {
        val jsTrace = val::array();
        for (size_t i = 0; i < out.trace.size(); ++i) {
            const auto& st = out.trace[i];
            val step = val::object();
            step.set("action", st.action);
            step.set("depth", st.depth);
            step.set("patternNode", st.patternNode);
            step.set("targetNode", st.targetNode);
            jsTrace.set(i, step);
        }
        res.set("trace", jsTrace);
        res.set("traceTruncated", out.traceTruncated);
    }

    return res;
}

val solveSubgraphDefault(const val& patternObj, const val& targetObj) {
    return solveSubgraph(patternObj, targetObj, val::undefined());
}

val solveNodeCover(const val& patternObj, const val& targetObj, const val& optionsObj) {
    auto t0 = std::chrono::steady_clock::now();

    bool undirected = false;
    bool useEdgeLabels = true;
    bool allowSelfLoops = false;
    bool storeCompact = true;
    size_t maxCompact = 1000;
    double timeoutMs = 5000.0;

    if (!optionsObj.isUndefined() && !optionsObj.isNull()) {
        if (!optionsObj["undirected"].isUndefined()) undirected = optionsObj["undirected"].as<bool>();
        if (!optionsObj["useEdgeLabels"].isUndefined()) useEdgeLabels = optionsObj["useEdgeLabels"].as<bool>();
        if (!optionsObj["allowSelfLoops"].isUndefined()) allowSelfLoops = optionsObj["allowSelfLoops"].as<bool>();
        if (!optionsObj["storeCompactSolutions"].isUndefined()) storeCompact = optionsObj["storeCompactSolutions"].as<bool>();
        if (!optionsObj["maxCompactSolutions"].isUndefined()) maxCompact = optionsObj["maxCompactSolutions"].as<size_t>();
        if (!optionsObj["timeoutMs"].isUndefined()) timeoutMs = optionsObj["timeoutMs"].as<double>();
    }

    ARGraph<NodeLabel, EdgeLabel> patt = buildGraph(patternObj, undirected, useEdgeLabels, allowSelfLoops);
    ARGraph<NodeLabel, EdgeLabel> targ = buildGraph(targetObj, undirected, useEdgeLabels, allowSelfLoops);

    auto ncr = MatchNodeCoverMonomorphism(&patt, &targ, storeCompact, maxCompact, timeoutMs);
    double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    val res = val::object();
    res.set("totalCount", static_cast<double>(ncr.total_count));
    res.set("coverMatches", static_cast<double>(ncr.cover_matches));
    res.set("coverSize", ncr.cover_size);
    res.set("indepSize", ncr.indep_size);
    res.set("truncated", ncr.truncated);
    res.set("timedOut", ncr.timed_out);
    res.set("elapsedMs", elapsedMs);

    val jsCover = val::array();
    for (size_t i = 0; i < ncr.cover_nodes.size(); ++i) jsCover.set(i, ncr.cover_nodes[i]);
    res.set("coverNodes", jsCover);

    val jsIndep = val::array();
    for (size_t i = 0; i < ncr.indep_nodes.size(); ++i) jsIndep.set(i, ncr.indep_nodes[i]);
    res.set("indepNodes", jsIndep);

    val jsCompact = val::array();
    for (size_t i = 0; i < ncr.compact_solutions.size(); ++i) {
        const auto& cs = ncr.compact_solutions[i];
        val obj = val::object();
        obj.set("count", static_cast<double>(cs.count));
        val cm = val::array();
        for (size_t j = 0; j < cs.cover_mapping.size(); ++j) {
            val pair = val::array();
            pair.set(0, cs.cover_mapping[j].first);
            pair.set(1, cs.cover_mapping[j].second);
            cm.set(j, pair);
        }
        obj.set("coverMapping", cm);
        val lc = val::array();
        for (size_t j = 0; j < cs.leaf_candidates.size(); ++j) {
            val entry = val::object();
            entry.set("patternNode", cs.leaf_candidates[j].first);
            val cands = val::array();
            for (size_t k = 0; k < cs.leaf_candidates[j].second.size(); ++k)
                cands.set(k, cs.leaf_candidates[j].second[k]);
            entry.set("candidates", cands);
            lc.set(j, entry);
        }
        obj.set("leafCandidates", lc);
        jsCompact.set(i, obj);
    }
    res.set("compactSolutions", jsCompact);
    return res;
}

val solveNodeCoverDefault(const val& patternObj, const val& targetObj) {
    return solveNodeCover(patternObj, targetObj, val::undefined());
}

val validateCandidatesWasm(const val& patternObj, const val& targetObj, const val& optionsObj) {
    auto t0 = std::chrono::steady_clock::now();

    bool induced = true;
    bool undirected = false;
    bool useEdgeLabels = true;
    bool allowSelfLoops = false;
    bool signalOnly = false;
    double timeoutMs = 5000.0;

    if (!optionsObj.isUndefined() && !optionsObj.isNull()) {
        if (!optionsObj["induced"].isUndefined()) induced = optionsObj["induced"].as<bool>();
        if (!optionsObj["undirected"].isUndefined()) undirected = optionsObj["undirected"].as<bool>();
        if (!optionsObj["useEdgeLabels"].isUndefined()) useEdgeLabels = optionsObj["useEdgeLabels"].as<bool>();
        if (!optionsObj["allowSelfLoops"].isUndefined()) allowSelfLoops = optionsObj["allowSelfLoops"].as<bool>();
        if (!optionsObj["signalOnly"].isUndefined()) signalOnly = optionsObj["signalOnly"].as<bool>();
        if (!optionsObj["timeoutMs"].isUndefined()) timeoutMs = optionsObj["timeoutMs"].as<double>();
    }

    ARGraph<NodeLabel, EdgeLabel> patt = buildGraph(patternObj, undirected, useEdgeLabels, allowSelfLoops);
    ARGraph<NodeLabel, EdgeLabel> targ = buildGraph(targetObj, undirected, useEdgeLabels, allowSelfLoops);

    auto vr = ValidateCandidates(&patt, &targ, !induced, signalOnly, timeoutMs);
    double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    val res = val::object();
    res.set("solverCalls", static_cast<double>(vr.solver_calls));
    res.set("timedOut", vr.timed_out);
    res.set("elapsedMs", elapsedMs);

    val jsSig = val::array();
    for (size_t i = 0; i < vr.signal_nodes.size(); ++i) jsSig.set(i, vr.signal_nodes[i]);
    res.set("signalNodes", jsSig);

    val jsCands = val::array();
    for (size_t u = 0; u < vr.candidates.size(); ++u) {
        val arr = val::array();
        for (size_t j = 0; j < vr.candidates[u].size(); ++j)
            arr.set(j, vr.candidates[u][j]);
        jsCands.set(u, arr);
    }
    res.set("candidates", jsCands);
    return res;
}

val validateCandidatesDefault(const val& patternObj, const val& targetObj) {
    return validateCandidatesWasm(patternObj, targetObj, val::undefined());
}

} // namespace

EMSCRIPTEN_BINDINGS(vf3_wasm) {
    function("solveSubgraph", &solveSubgraphDefault);
    function("solveSubgraph", &solveSubgraph);
    function("solveNodeCover", &solveNodeCoverDefault);
    function("solveNodeCover", &solveNodeCover);
    function("validateCandidates", &validateCandidatesDefault);
    function("validateCandidates", &validateCandidatesWasm);
}
