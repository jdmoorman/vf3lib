#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include "ARGraph.hpp"
#include "FastCheck.hpp"
#include "MatchingEngine.hpp"
#include "NodeClassifier.hpp"
#include "ProbabilityStrategy.hpp"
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

ARGraph<NodeLabel, EdgeLabel> buildGraph(const val& graphObj, bool undirected, bool useEdgeLabels) {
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

    MemoryARGLoader<NodeLabel, EdgeLabel> loader(nodeLabels, src, dst, edgeLabels, undirected, true);
    return ARGraph<NodeLabel, EdgeLabel>(&loader);
}

val solveSubgraph(const val& patternObj, const val& targetObj, const val& optionsObj) {
    auto t0 = std::chrono::steady_clock::now();

    std::string algorithm = "vf3";
    bool induced = true;
    bool undirected = false;
    bool useEdgeLabels = true;
    SearchLimits limits;

    if (!optionsObj.isUndefined() && !optionsObj.isNull()) {
        if (!optionsObj["algorithm"].isUndefined()) algorithm = optionsObj["algorithm"].as<std::string>();
        if (!optionsObj["induced"].isUndefined()) induced = optionsObj["induced"].as<bool>();
        if (!optionsObj["undirected"].isUndefined()) undirected = optionsObj["undirected"].as<bool>();
        if (!optionsObj["useEdgeLabels"].isUndefined()) useEdgeLabels = optionsObj["useEdgeLabels"].as<bool>();
        if (!optionsObj["maxSolutions"].isUndefined()) limits.maxSolutions = optionsObj["maxSolutions"].as<size_t>();
        if (!optionsObj["timeoutMs"].isUndefined()) limits.timeoutMs = optionsObj["timeoutMs"].as<double>();
        if (!optionsObj["recordTrace"].isUndefined()) limits.recordTrace = optionsObj["recordTrace"].as<bool>();
        if (!optionsObj["maxTraceSteps"].isUndefined()) limits.maxTraceSteps = optionsObj["maxTraceSteps"].as<size_t>();
    }

    ARGraph<NodeLabel, EdgeLabel> patt = buildGraph(patternObj, undirected, useEdgeLabels);
    ARGraph<NodeLabel, EdgeLabel> targ = buildGraph(targetObj, undirected, useEdgeLabels);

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
            if (algorithm == "vf3l") {
                using StateL = VF3LightSubState<NodeLabel, NodeLabel, EdgeLabel, EdgeLabel>;
                StateL s0(&patt, &targ, classPatt.data(), classTarg.data(), classesCount, sorted.data(), edgeInduced);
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

} // namespace

EMSCRIPTEN_BINDINGS(vf3_wasm) {
    function("solveSubgraph", &solveSubgraphDefault);
    function("solveSubgraph", &solveSubgraph);
}
