#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ARGraph.hpp"
#include "Error.hpp"
#include "FastCheck.hpp"
#include "MatchingEngine.hpp"
#include "NodeClassifier.hpp"
#include "ProbabilityStrategy.hpp"
#include "SymmetryBreaker.hpp"
#include "VF3LightSubState.hpp"
#include "VF3NodeSorter.hpp"
#include "VF3SubState.hpp"
#include "loaders/EdgeStreamARGLoader.hpp"
#include "loaders/FastStreamARGLoader.hpp"
#include "loaders/MemoryARGLoader.hpp"
#include "parallel/ParallelMatchingEngine.hpp"
#include "parallel/ParallelMatchingEngineWLS.hpp"

using namespace vflib;

#define REQUIRE(cond)                                                               \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::cerr << "FAIL at " << __FILE__ << ":" << __LINE__ << ": " #cond    \
                      << std::endl;                                                 \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)

// Helper: run VF3, VF3L, VF3P (GSS), and VF3P (WLS) on the same pair and verify identical counts
template <typename Node, typename Edge>
size_t run_all_engines(ARGraph<Node, Edge>& patt, ARGraph<Node, Edge>& targ,
                       bool edge_induced, bool store_solutions = false, int threads = 4) {
    FastCheck<Node, Node, Edge, Edge> fc(&patt, &targ);
    if (!fc.CheckSubgraphIsomorphism()) return 0;

    NodeClassifier<Node, Edge> targ_cls(&targ);
    NodeClassifier<Node, Edge> patt_cls(&patt, targ_cls);
    auto class_patt = patt_cls.GetClasses();
    auto class_targ = targ_cls.GetClasses();
    uint32_t classes_count = patt_cls.CountClasses();

    VF3NodeSorter<Node, Edge, SubIsoNodeProbability<Node, Edge>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);

    // 1. VF3
    using S3 = VF3SubState<Node, Node, Edge, Edge>;
    S3 s3(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    MatchingEngine<S3> me3(store_solutions);
    me3.FindAllMatchings(s3);
    size_t c3 = me3.GetSolutionsCount();

    // 2. VF3L
    using SL = VF3LightSubState<Node, Node, Edge, Edge>;
    SL sl(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    MatchingEngine<SL> mel(store_solutions);
    mel.FindAllMatchings(sl);
    size_t cl = mel.GetSolutionsCount();

    // 3. VF3P (GSS)
    using SP = VF3ParallelSubState<Node, Node, Edge, Edge>;
    SP sp(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    ParallelMatchingEngine<SP> mep(threads, store_solutions, -1);
    mep.FindAllMatchings(sp);
    size_t cp = mep.GetSolutionsCount();

    // 4. VF3P (WLS)
    SP spw(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    ParallelMatchingEngineWLS<SP> mepw(threads, store_solutions, -1, 3, 10);
    mepw.FindAllMatchings(spw);
    size_t cpw = mepw.GetSolutionsCount();

    REQUIRE(c3 == cl);
    REQUIRE(c3 == cp);
    REQUIRE(c3 == cpw);
    if (store_solutions) {
        std::vector<MatchingSolution> v3, vl, vp, vpw;
        me3.GetSolutions(v3);
        mel.GetSolutions(vl);
        mep.GetSolutions(vp);
        mepw.GetSolutions(vpw);
        REQUIRE(v3.size() == c3);
        REQUIRE(vl.size() == cl);
        REQUIRE(vp.size() == cp);
        REQUIRE(vpw.size() == cpw);
    }
    return c3;
}

// 1. Regression test for FastStreamARGLoader (directed, undirected, unsorted, dup edges, string attrs) & EdgeStreamARGLoader
void test_stream_loaders() {
    const std::string grf =
        "# comment header\n"
        "3\n"
        "0 10\n"
        "1 20\n"
        "2 30\n"
        "3\n"
        "0 2 9\n"
        "0 1 5\n"
        "0 1 7\n" // duplicate key: last-write-wins (7), plus unsorted (2 before 1)
        "1\n"
        "1 2 8\n"
        "0\n";

    std::istringstream ss1(grf);
    FastStreamARGLoader<int32_t, int32_t> fsl(ss1, false);
    ARGraph<int32_t, int32_t> g1(&fsl);
    REQUIRE(g1.NodeCount() == 3);
    REQUIRE(g1.GetNodeAttr(0) == 10);
    REQUIRE(g1.GetNodeAttr(2) == 30);
    REQUIRE(g1.OutEdgeCount(0) == 2);
    REQUIRE(g1.GetEdgeAttr(0, 1) == 7);
    REQUIRE(g1.GetEdgeAttr(0, 2) == 9);
    REQUIRE(g1.GetEdgeAttr(1, 2) == 8);

    // Undirected mode
    std::istringstream ss2(grf);
    FastStreamARGLoader<int32_t, int32_t> fslu(ss2, true);
    ARGraph<int32_t, int32_t> g2(&fslu);
    REQUIRE(g2.NodeCount() == 3);
    REQUIRE(g2.HasEdge(1, 0));
    REQUIRE(g2.HasEdge(2, 0));
    REQUIRE(g2.HasEdge(2, 1));
    REQUIRE(g2.GetEdgeAttr(1, 0) == 7);

    // String attributes fallback path
    const std::string str_grf =
        "2\n"
        "0 alpha\n"
        "1 beta\n"
        "1\n"
        "0 1 gamma\n"
        "0\n";
    std::istringstream ss_str(str_grf);
    FastStreamARGLoader<std::string, std::string> fsl_str(ss_str, false);
    ARGraph<std::string, std::string> g_str(&fsl_str);
    REQUIRE(g_str.GetNodeAttr(0) == "alpha");
    REQUIRE(g_str.GetNodeAttr(1) == "beta");
    REQUIRE(g_str.GetEdgeAttr(0, 1) == "gamma");

    // EdgeStreamARGLoader (1-indexed edge list)
    std::istringstream ss3("# edge list (1-indexed)\n1 2\n2 3\n");
    EdgeStreamARGLoader<int32_t, int32_t> esl(ss3, false, true);
    ARGraph<int32_t, int32_t> g3(&esl);
    REQUIRE(g3.NodeCount() == 3);
    REQUIRE(g3.OutEdgeCount() == 2);
    std::cout << "[PASS] test_stream_loaders" << std::endl;
}

// 2. Regression test for lazy ARGraph::NodeAttrCount/EdgeAttrCount, HasAtLeast*Attrs, and cache invalidation
void test_argraph_lazy_attr_counts() {
    MemoryARGLoader<int32_t, int32_t> ml({1, 2, 1, 3}, {0, 1, 2}, {1, 2, 3}, {10, 20, 10});
    ARGraph<int32_t, int32_t> g(&ml);

    REQUIRE(g.HasAtLeastNodeAttrs(0));
    REQUIRE(g.HasAtLeastNodeAttrs(1));
    REQUIRE(g.HasAtLeastNodeAttrs(3));
    REQUIRE(!g.HasAtLeastNodeAttrs(4));
    REQUIRE(g.NodeAttrCount() == 3);

    REQUIRE(g.HasAtLeastEdgeAttrs(2));
    REQUIRE(!g.HasAtLeastEdgeAttrs(3));
    REQUIRE(g.EdgeAttrCount() == 2);

    int32_t new_n = 99, new_e = 77;
    g.SetNodeAttr(0, new_n);
    g.SetEdgeAttr(0, 1, new_e);
    REQUIRE(g.NodeAttrCount() == 4);
    REQUIRE(g.EdgeAttrCount() == 3);
    REQUIRE(g.HasAtLeastNodeAttrs(4));
    REQUIRE(g.HasAtLeastEdgeAttrs(3));
    std::cout << "[PASS] test_argraph_lazy_attr_counts" << std::endl;
}

// 3. Regression test for Error.hpp throwing std::runtime_error instead of UB/exit(1)
void test_error_throws_exception() {
    bool caught1 = false;
    try {
        MemoryARGLoader<int32_t, int32_t> bad({0, 1}, {0}, {5}, {0});
    } catch (const std::runtime_error&) {
        caught1 = true;
    }
    REQUIRE(caught1);

    bool caught2 = false;
    try {
        std::istringstream bad_grf("2\n0 1\n9 2\n0\n0\n");
        FastStreamARGLoader<int32_t, int32_t> fsl(bad_grf);
    } catch (const std::runtime_error&) {
        caught2 = true;
    }
    REQUIRE(caught2);
    std::cout << "[PASS] test_error_throws_exception" << std::endl;
}

// 4. Regression test for VF3SubState & VF3LightSubState repeated runs (zero leaks under ASan)
void test_vf3_and_vf3l_repeated_no_leaks() {
    MemoryARGLoader<int32_t, int32_t> pl({0, 0, 0}, {0, 1, 2}, {1, 2, 0}, {1, 1, 1});
    MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0, 0, 0},
                                         {0, 1, 2, 2, 3, 4, 0},
                                         {1, 2, 0, 3, 4, 2, 3},
                                         {1, 1, 1, 1, 1, 1, 1});
    ARGraph<int32_t, int32_t> patt(&pl), targ(&tl);

    for (int iter = 0; iter < 50; ++iter) {
        size_t cnt = run_all_engines(patt, targ, false, true, 2);
        REQUIRE(cnt == 6); // 2 directed triangles x 3 rotations
    }
    std::cout << "[PASS] test_vf3_and_vf3l_repeated_no_leaks" << std::endl;
}

// 5. Regression test for VF3NodeSorter empty graphs and disconnected patterns
void test_sorters_empty_and_disconnected() {
    MemoryARGLoader<int32_t, int32_t> empty_l({}, {}, {}, {});
    MemoryARGLoader<int32_t, int32_t> targ_l({0, 0, 0, 0, 0}, {0, 2}, {1, 3}, {1, 1});
    ARGraph<int32_t, int32_t> empty_g(&empty_l), targ(&targ_l);

    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> vf3s(&targ);
    REQUIRE(vf3s.SortNodes(&empty_g).empty());

    MemoryARGLoader<int32_t, int32_t> disc_l({0, 0, 0, 0, 0}, {0, 2}, {1, 3}, {1, 1});
    ARGraph<int32_t, int32_t> disc(&disc_l);

    auto ord_vf3 = vf3s.SortNodes(&disc);
    REQUIRE(ord_vf3.size() == 5);
    std::set<nodeID_t> s1(ord_vf3.begin(), ord_vf3.end());
    REQUIRE(s1.size() == 5);

    size_t cnt = run_all_engines(disc, targ, false, true, 2);
    REQUIRE(cnt == 2);
    std::cout << "[PASS] test_sorters_empty_and_disconnected" << std::endl;
}

// 6. Regression test for NodeClassifier inherited classmap collision & classes_count OOB
void test_node_classifier_unseen_pattern_labels() {
    MemoryARGLoader<int32_t, int32_t> tl({10, 11, 10, 11}, {0, 1, 2, 3}, {1, 2, 3, 0}, {1, 1, 1, 1});
    MemoryARGLoader<int32_t, int32_t> pl({10, 99, 100}, {0, 1}, {1, 2}, {1, 1});
    ARGraph<int32_t, int32_t> targ(&tl), patt(&pl);

    NodeClassifier<int32_t, int32_t> targ_cls(&targ);
    NodeClassifier<int32_t, int32_t> patt_cls(&patt, targ_cls);

    REQUIRE(targ_cls.CountClasses() == 2);
    REQUIRE(patt_cls.CountClasses() == 4);

    auto ct = targ_cls.GetClasses();
    auto cp = patt_cls.GetClasses();
    REQUIRE(cp[0] == ct[0]);
    REQUIRE(cp[1] >= 2);
    REQUIRE(cp[2] >= 2);
    REQUIRE(cp[1] != cp[2]);

    size_t cnt = run_all_engines(patt, targ, false, false, 2);
    REQUIRE(cnt == 0);
    std::cout << "[PASS] test_node_classifier_unseen_pattern_labels" << std::endl;
}

// 7. Regression test for ProbabilityStrategy edge cases (empty target, OOB degrees, unseen labels)
void test_probability_strategy_edge_cases() {
    MemoryARGLoader<int32_t, int32_t> empty_l({}, {}, {}, {});
    ARGraph<int32_t, int32_t> empty_g(&empty_l);
    {
        SubIsoNodeProbability<int32_t, int32_t> p_empty(&empty_g);
        IsoNodeProbability<int32_t, int32_t> p_iso_empty(&empty_g);
        UniformProbability<int32_t, int32_t> p_uni(&empty_g);
        REQUIRE(p_uni.GetProbability(&empty_g, 0) == 0.0);
    }

    MemoryARGLoader<int32_t, int32_t> tl({10, 10}, {0}, {1}, {0});
    MemoryARGLoader<int32_t, int32_t> pl({99, 10, 10}, {0, 0}, {1, 2}, {0, 0});
    ARGraph<int32_t, int32_t> targ(&tl), patt(&pl);

    IsoNodeProbability<int32_t, int32_t> iso_p(&targ);
    SubIsoNodeProbability<int32_t, int32_t> sub_p(&targ);
    REQUIRE(iso_p.GetProbability(&patt, 0) == 0.0);
    REQUIRE(sub_p.GetProbability(&patt, 0) == 0.0);
    std::cout << "[PASS] test_probability_strategy_edge_cases" << std::endl;
}

// 8. Regression test for MatchingVisitor virtual destructor & early stop
template <typename VFState>
class CapVisitor : public MatchingVisitor<VFState> {
public:
    explicit CapVisitor(size_t cap) : cap_(cap), seen_(0) {}
    bool operator()(VFState&) override {
        return ++seen_ >= cap_;
    }
    size_t seen() const { return seen_; }
private:
    size_t cap_;
    size_t seen_;
};

void test_matching_visitor_early_stop() {
    std::vector<int32_t> pl(3, 0), tl(5, 0);
    std::vector<nodeID_t> ps, pd, ts, td;
    for (uint32_t i = 0; i < 3; ++i)
        for (uint32_t j = 0; j < 3; ++j)
            if (i != j) { ps.push_back(i); pd.push_back(j); }
    for (uint32_t i = 0; i < 5; ++i)
        for (uint32_t j = 0; j < 5; ++j)
            if (i != j) { ts.push_back(i); td.push_back(j); }

    MemoryARGLoader<int32_t, int32_t> pload(pl, ps, pd), tload(tl, ts, td);
    ARGraph<int32_t, int32_t> patt(&pload), targ(&tload);
    NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
    auto cp = pc.GetClasses(), ct = tc.GetClasses();
    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);

    using S3 = VF3SubState<int32_t, int32_t, int32_t, int32_t>;
    CapVisitor<S3> vis(5);
    S3 s0(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), false);
    MatchingEngine<S3> me(&vis, true);
    me.FindAllMatchings(s0);

    REQUIRE(vis.seen() == 5);
    REQUIRE(me.GetSolutionsCount() == 5);
    std::vector<MatchingSolution> sols;
    me.GetSolutions(sols);
    REQUIRE(sols.size() == 5);
    std::cout << "[PASS] test_matching_visitor_early_stop" << std::endl;
}

// 9. Regression test for VF3ParallelSubState edgeInduced copy & operator=
void test_vf3p_edge_induced_and_assignment() {
    MemoryARGLoader<int32_t, int32_t> pl({0, 0, 0}, {0, 1}, {1, 2}, {0, 0});
    MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0}, {0, 1, 0}, {1, 2, 2}, {0, 0, 0});
    ARGraph<int32_t, int32_t> patt(&pl), targ(&tl);

    REQUIRE(run_all_engines(patt, targ, false, true, 4) == 0);
    REQUIRE(run_all_engines(patt, targ, true, true, 4) == 1);

    NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
    auto cp = pc.GetClasses(), ct = tc.GetClasses();
    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);
    using SP = VF3ParallelSubState<int32_t, int32_t, int32_t, int32_t>;
    SP a(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), true);
    SP b(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), false);
    b = a;
    ParallelMatchingEngine<SP> mep(2, true, -1);
    mep.FindAllMatchings(b);
    REQUIRE(mep.GetSolutionsCount() == 1);
    std::cout << "[PASS] test_vf3p_edge_induced_and_assignment" << std::endl;
}

// 10. Regression test for ParallelMatchingEngine thread safety, ResetSolutionCounter, and virtual ~MatchingEngine
void test_vf3p_thread_safety_and_reset() {
    std::vector<int32_t> pl(3, 0), tl(7, 0);
    std::vector<nodeID_t> ps, pd, ts, td;
    for (uint32_t i = 0; i < 3; ++i)
        for (uint32_t j = 0; j < 3; ++j)
            if (i != j) { ps.push_back(i); pd.push_back(j); }
    for (uint32_t i = 0; i < 7; ++i)
        for (uint32_t j = 0; j < 7; ++j)
            if (i != j) { ts.push_back(i); td.push_back(j); }

    MemoryARGLoader<int32_t, int32_t> pload(pl, ps, pd), tload(tl, ts, td);
    ARGraph<int32_t, int32_t> patt(&pload), targ(&tload);
    NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
    auto cp = pc.GetClasses(), ct = tc.GetClasses();
    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);

    using SP = VF3ParallelSubState<int32_t, int32_t, int32_t, int32_t>;
    MatchingEngine<SP>* me = new ParallelMatchingEngine<SP>(4, true, -1);
    for (int rep = 0; rep < 5; ++rep) {
        me->ResetSolutionCounter();
        SP s0(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), false);
        me->FindAllMatchings(s0);
        REQUIRE(me->GetSolutionsCount() == 210);
        std::vector<MatchingSolution> sols;
        me->GetSolutions(sols);
        REQUIRE(sols.size() == 210);
    }
    delete me;
    std::cout << "[PASS] test_vf3p_thread_safety_and_reset" << std::endl;
}

// 11. Regression test for edge-labeled matching (directed & undirected) and hub non-edge crossover
void test_edge_labels_and_hub_non_edge() {
    MemoryARGLoader<int32_t, int32_t> pl({0, 0, 0}, {0, 1, 2}, {1, 2, 0}, {1, 2, 3});
    MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0, 0, 0, 0},
                                         {0, 1, 2, 3, 4, 5},
                                         {1, 2, 0, 4, 5, 3},
                                         {1, 2, 3, 1, 2, 9});
    ARGraph<int32_t, int32_t> patt(&pl), targ(&tl);
    REQUIRE(run_all_engines(patt, targ, false, true, 4) == 1);

    // Undirected labeled test
    MemoryARGLoader<int32_t, int32_t> plu({0, 0, 0}, {0, 1}, {1, 2}, {5, 6}, true);
    MemoryARGLoader<int32_t, int32_t> tlu({0, 0, 0, 0}, {0, 1, 2}, {1, 2, 3}, {5, 6, 5}, true);
    ARGraph<int32_t, int32_t> pattu(&plu), targu(&tlu);
    REQUIRE(run_all_engines(pattu, targu, false, true, 4) == 2);

    // Hub star (node 0 has 64 out-edges and 64 in-edges) to exercise core-side vs neighbor-scan non-edge branches
    const uint32_t N = 65;
    std::vector<int32_t> hl(N, 0);
    std::vector<nodeID_t> hs, hd;
    std::vector<int32_t> he;
    for (uint32_t i = 1; i < N; ++i) {
        hs.push_back(0); hd.push_back(i); he.push_back(1);
        hs.push_back(i); hd.push_back(0); he.push_back(1);
    }
    // Add a chord 1->2 so path 0->1->2 has a forbidden shortcut 0->2 in node-induced mode
    hs.push_back(1); hd.push_back(2); he.push_back(1);
    MemoryARGLoader<int32_t, int32_t> htl(hl, hs, hd, he);
    MemoryARGLoader<int32_t, int32_t> hpl({0, 0, 0}, {0, 1}, {1, 2}, {1, 1});
    ARGraph<int32_t, int32_t> hp(&hpl), ht(&htl);
    // All engines must agree on both node-induced and edge-induced over hub target
    size_t ind = run_all_engines(hp, ht, false, false, 4);
    size_t eind = run_all_engines(hp, ht, true, false, 4);
    REQUIRE(eind > ind);
    std::cout << "[PASS] test_edge_labels_and_hub_non_edge" << std::endl;
}

// 12. Self-loop feasibility (induced & monomorphism, with edge labels) + edge-label-aware ordering + sorter overloads
void test_self_loops_and_edge_label_ordering() {
    // Target: 0->1 (e=1), 1->2 (e=1), 0->0 (self-loop e=7), 1->1 (self-loop e=9)
    MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0}, {0, 1, 0, 1}, {1, 2, 0, 1}, {1, 1, 7, 9}, false, false);
    ARGraph<int32_t, int32_t> targ(&tl);
    REQUIRE(targ.HasSelfLoops());

    // Pattern A: 0->1 (e=1) with self-loop 0->0 (e=7) -> only maps (0->0, 1->1)
    MemoryARGLoader<int32_t, int32_t> pa_l({0, 0}, {0, 0}, {1, 0}, {1, 7}, false, false);
    ARGraph<int32_t, int32_t> pa(&pa_l);
    REQUIRE(pa.HasSelfLoops());

    // Pattern B: 0->1 (e=1) with NO self-loop -> 0 induced matches (0 and 1 have self-loops), 2 mono matches
    MemoryARGLoader<int32_t, int32_t> pb_l({0, 0}, {0}, {1}, {1}, false, false);
    ARGraph<int32_t, int32_t> pb(&pb_l);
    REQUIRE(!pb.HasSelfLoops());

    auto count_vf3l_and_p = [&](ARGraph<int32_t, int32_t>& patt, bool edge_induced) -> size_t {
        NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
        auto cp = pc.GetClasses(), ct = tc.GetClasses();
        VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
        auto ord = sorter.SortNodes(&patt);
        using SL = VF3LightSubState<int32_t, int32_t, int32_t, int32_t>;
        SL sl(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), ord.data(), edge_induced);
        MatchingEngine<SL> mel(false);
        mel.FindAllMatchings(sl);

        using SP = VF3ParallelSubState<int32_t, int32_t, int32_t, int32_t>;
        SP sp(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), ord.data(), edge_induced);
        ParallelMatchingEngine<SP> mep(2, false, -1);
        mep.FindAllMatchings(sp);
        REQUIRE(mel.GetSolutionsCount() == mep.GetSolutionsCount());
        return mel.GetSolutionsCount();
    };

    // Pattern A has self-loop 0->0(7), 0->1(1): in induced mode, node 1 has self-loop 1->1(9) so (0->0,1->1) fails induced!
    REQUIRE(count_vf3l_and_p(pa, false) == 0);
    // In monomorphism mode, (0->0, 1->1) is valid (extra self-loop on 1 is allowed)!
    REQUIRE(count_vf3l_and_p(pa, true) == 1);
    // Pattern B (0->1, no self-loops): 0 induced (both 0 and 1 have self-loops), 2 monomorphism (0->1 and 1->2)
    REQUIRE(count_vf3l_and_p(pb, false) == 0);
    REQUIRE(count_vf3l_and_p(pb, true) == 2);

    // Edge-label-aware SubIsoNodeProbability: rare edge label 99 should be prioritized first
    std::vector<int32_t> el_nl(100, 0);
    std::vector<nodeID_t> el_s, el_d;
    std::vector<int32_t> el_a;
    for (uint32_t i = 0; i < 99; ++i) {
        el_s.push_back(i); el_d.push_back(i + 1); el_a.push_back(1);
    }
    el_s.push_back(0); el_d.push_back(2); el_a.push_back(99); // rare edge (1%)
    MemoryARGLoader<int32_t, int32_t> el_tl(el_nl, el_s, el_d, el_a);
    ARGraph<int32_t, int32_t> el_targ(&el_tl);

    // Pattern: path 0->1(1)->2(1)->3(99): node 2 and 3 touch rare edge 99, so root must be 2 or 3
    MemoryARGLoader<int32_t, int32_t> el_pl({0, 0, 0, 0}, {0, 1, 2}, {1, 2, 3}, {1, 1, 99});
    ARGraph<int32_t, int32_t> el_patt(&el_pl);
    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> el_sorter(&el_targ);
    auto el_ord = el_sorter.SortNodes(&el_patt);
    REQUIRE(el_ord.size() == 4);
    REQUIRE(el_ord[0] == 2 || el_ord[0] == 3);

    // SortNodesStartingAt and SortNodesWithPrefix
    auto ord_root1 = el_sorter.SortNodesStartingAt(&el_patt, 1);
    REQUIRE(ord_root1.size() == 4 && ord_root1[0] == 1);
    std::vector<uint8_t> pref = {1, 0, 1, 0};
    auto ord_pref = el_sorter.SortNodesWithPrefix(&el_patt, pref);
    REQUIRE(ord_pref.size() == 4);
    REQUIRE(pref[ord_pref[0]] == 1 && pref[ord_pref[1]] == 1);
    REQUIRE(pref[ord_pref[2]] == 0 && pref[ord_pref[3]] == 0);

    std::cout << "[PASS] test_self_loops_and_edge_label_ordering" << std::endl;
}

// 13. Pattern symmetry breaking: Aut(G1) order, unique-orbit bijection, induced & mono, serial & parallel, large K12
void test_symmetry_breaking() {
    auto verify_sym = [](ARGraph<int32_t, int32_t>& patt, ARGraph<int32_t, int32_t>& targ,
                         bool edge_induced, uint64_t expected_aut) {
        NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
        auto cp = pc.GetClasses(), ct = tc.GetClasses();
        uint32_t ncls = pc.CountClasses();
        VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
        auto ord = sorter.SortNodes(&patt);

        auto sym = ComputeSymmetryConstraints(&patt, ord);
        REQUIRE(!sym.aut_overflow);
        REQUIRE(sym.aut_size == expected_aut);

        using SL = VF3LightSubState<int32_t, int32_t, int32_t, int32_t>;
        SL raw_s(&patt, &targ, cp.data(), ct.data(), ncls, ord.data(), edge_induced);
        MatchingEngine<SL> raw_me(false);
        raw_me.FindAllMatchings(raw_s);
        size_t raw_cnt = raw_me.GetSolutionsCount();

        SL sym_s(&patt, &targ, cp.data(), ct.data(), ncls, ord.data(), edge_induced, &sym.sym_lt);
        MatchingEngine<SL> sym_me(true);
        sym_me.FindAllMatchings(sym_s);
        size_t sym_cnt = sym_me.GetSolutionsCount();
        REQUIRE(sym_cnt * sym.aut_size == raw_cnt);

        using SP = VF3ParallelSubState<int32_t, int32_t, int32_t, int32_t>;
        SP sym_sp(&patt, &targ, cp.data(), ct.data(), ncls, ord.data(), edge_induced, &sym.sym_lt);
        ParallelMatchingEngineWLS<SP> sym_mep(4, false, -1, 3, 10);
        sym_mep.FindAllMatchings(sym_sp);
        REQUIRE(sym_mep.GetSolutionsCount() == sym_cnt);
    };

    // (a) K5 in K11: |Aut(K5)| = 120, unique = C(11,5) = 462, raw = 55440
    auto make_clique = [](uint32_t n) {
        std::vector<int32_t> nl(n, 0);
        std::vector<nodeID_t> s, d;
        std::vector<int32_t> e;
        for (uint32_t i = 0; i < n; ++i)
            for (uint32_t j = 0; j < n; ++j)
                if (i != j) { s.push_back(i); d.push_back(j); e.push_back(1); }
        MemoryARGLoader<int32_t, int32_t> loader(nl, s, d, e);
        return ARGraph<int32_t, int32_t>(&loader);
    };
    auto k5 = make_clique(5), k11 = make_clique(11);
    verify_sym(k5, k11, false, 120);
    verify_sym(k5, k11, true, 120);

    // (b) Undirected 4-cycle C4 in 3x3 grid with diagonal chords: |Aut(C4)| = 8
    {
        MemoryARGLoader<int32_t, int32_t> c4_l({0, 0, 0, 0}, {0, 1, 2, 3}, {1, 2, 3, 0}, {1, 1, 1, 1}, true);
        ARGraph<int32_t, int32_t> c4(&c4_l);
        std::vector<nodeID_t> gs, gd;
        for (uint32_t r = 0; r < 3; ++r) {
            for (uint32_t c = 0; c < 3; ++c) {
                uint32_t u = r * 3 + c;
                if (c + 1 < 3) { gs.push_back(u); gd.push_back(u + 1); }
                if (r + 1 < 3) { gs.push_back(u); gd.push_back(u + 3); }
            }
        }
        gs.push_back(0); gd.push_back(4); // chord breaks inducedness on top-left square only
        MemoryARGLoader<int32_t, int32_t> grid_l(std::vector<int32_t>(9, 0), gs, gd,
                                                 std::vector<int32_t>(gs.size(), 1), true);
        ARGraph<int32_t, int32_t> grid(&grid_l);
        verify_sym(c4, grid, false, 8);
        verify_sym(c4, grid, true, 8);
    }

    // (c) 4-star (center 0 -> leaves 1,2,3,4): |Aut| = 24; edge labels break part of symmetry
    {
        MemoryARGLoader<int32_t, int32_t> star_l({0, 0, 0, 0, 0}, {0, 0, 0, 0}, {1, 2, 3, 4}, {1, 1, 1, 1});
        ARGraph<int32_t, int32_t> star(&star_l);
        MemoryARGLoader<int32_t, int32_t> star_el_l({0, 0, 0, 0, 0}, {0, 0, 0, 0}, {1, 2, 3, 4}, {1, 1, 2, 2});
        ARGraph<int32_t, int32_t> star_el(&star_el_l);

        // Target: hub 0 -> 1..7 with edges 1,1,1,1,2,2,2 + chord 1->2
        MemoryARGLoader<int32_t, int32_t> tl(
            std::vector<int32_t>(8, 0),
            {0, 0, 0, 0, 0, 0, 0, 1},
            {1, 2, 3, 4, 5, 6, 7, 2},
            {1, 1, 1, 1, 2, 2, 2, 1});
        ARGraph<int32_t, int32_t> targ(&tl);
        verify_sym(star, targ, false, 24);
        verify_sym(star, targ, true, 24);
        verify_sym(star_el, targ, false, 4); // 2! * 2!
        verify_sym(star_el, targ, true, 4);
    }

    // (d) Hemibrain Subgraph 1 (0<->1, 0->2, 1->2): |Aut| = 2; disconnected 2 directed edges: |Aut| = 2
    {
        MemoryARGLoader<int32_t, int32_t> sg1_l({0, 0, 0}, {0, 1, 0, 1}, {1, 0, 2, 2}, {1, 1, 1, 1});
        ARGraph<int32_t, int32_t> sg1(&sg1_l);
        verify_sym(sg1, k11, false, 2);
        verify_sym(sg1, k11, true, 2);

        MemoryARGLoader<int32_t, int32_t> disc_l({0, 0, 0, 0}, {0, 2}, {1, 3}, {1, 1});
        ARGraph<int32_t, int32_t> disc(&disc_l);
        MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0, 0, 0, 0}, {0, 2, 4, 1}, {1, 3, 5, 2}, {1, 1, 1, 1});
        ARGraph<int32_t, int32_t> targ(&tl);
        verify_sym(disc, targ, false, 2);
        verify_sym(disc, targ, true, 2);
    }

    // (e) Huge automorphism group: K12 has 12! = 479,001,600 automorphisms — must finish in <50ms
    {
        auto k12 = make_clique(12);
        std::vector<nodeID_t> ord(12);
        for (uint32_t i = 0; i < 12; ++i) ord[i] = i;
        auto sym12 = ComputeSymmetryConstraints(&k12, ord);
        REQUIRE(!sym12.aut_overflow);
        REQUIRE(sym12.aut_size == 479001600ULL);
        // After transitive reduction, each vertex i>0 has exactly 1 constraint (i-1 < i)
        REQUIRE(sym12.sym_lt[0].empty());
        for (uint32_t i = 1; i < 12; ++i) {
            REQUIRE(sym12.sym_lt[i].size() == 1 && sym12.sym_lt[i][0] == i - 1);
        }
    }

    std::cout << "[PASS] test_symmetry_breaking" << std::endl;
}

int main() {
    test_stream_loaders();
    test_argraph_lazy_attr_counts();
    test_error_throws_exception();
    test_vf3_and_vf3l_repeated_no_leaks();
    test_sorters_empty_and_disconnected();
    test_node_classifier_unseen_pattern_labels();
    test_probability_strategy_edge_cases();
    test_matching_visitor_early_stop();
    test_vf3p_edge_induced_and_assignment();
    test_vf3p_thread_safety_and_reset();
    test_edge_labels_and_hub_non_edge();
    test_self_loops_and_edge_label_ordering();
    test_symmetry_breaking();
    std::cout << "ALL 13 TEST SUITES PASSED!" << std::endl;
    return 0;
}
