#include <cassert>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ARGEdit.hpp"
#include "ARGraph.hpp"
#include "Error.hpp"
#include "FastCheck.hpp"
#include "MatchingEngine.hpp"
#include "NodeClassifier.hpp"
#include "ProbabilityStrategy.hpp"
#include "RINodeSorter.hpp"
#include "VF3LightSubState.hpp"
#include "VF3NodeSorter.hpp"
#include "VF3SubState.hpp"
#include "loaders/ARGLoader.hpp"
#include "loaders/EdgeStreamARGLoader.hpp"
#include "loaders/FastStreamARGLoader.hpp"
#include "loaders/MemoryARGLoader.hpp"
#include "parallel/ParallelMatchingEngine.hpp"
#include "parallel/ParallelMatchingEngineWLS.hpp"
#include "parallel/VF3ParallelSubState.hpp"

using namespace vflib;

#define REQUIRE(cond)                                                               \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::cerr << "FAIL at " << __FILE__ << ":" << __LINE__ << ": " #cond    \
                      << std::endl;                                                 \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)

// Helper: run VF3, VF3L, and VF3P on the same pair of graphs and verify counts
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
    MatchingEngine<S3> me3(store_solutions, edge_induced);
    me3.FindAllMatchings(s3);
    size_t c3 = me3.GetSolutionsCount();

    // 2. VF3L
    using SL = VF3LightSubState<Node, Node, Edge, Edge>;
    SL sl(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    MatchingEngine<SL> mel(store_solutions, edge_induced);
    mel.FindAllMatchings(sl);
    size_t cl = mel.GetSolutionsCount();

    // 3. VF3P (GSS)
    using SP = VF3ParallelSubState<Node, Node, Edge, Edge>;
    SP sp(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    ParallelMatchingEngine<SP> mep(threads, store_solutions, false, -1);
    mep.FindAllMatchings(sp);
    size_t cp = mep.GetSolutionsCount();

    // 4. VF3P (WLS)
    SP spw(&patt, &targ, class_patt.data(), class_targ.data(), classes_count, sorted.data(), edge_induced);
    ParallelMatchingEngineWLS<SP> mepw(threads, store_solutions, false, -1, 3, 10);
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

// 1. Regression test for ARGEdit O(N^2) node cursor & O(d^2) edge cursor bugs
void test_argedit_linear_scaling() {
    const uint32_t N = 50000;
    const uint32_t HUB_DEG = 8000;

    ARGEdit<int32_t, int32_t> ed;
    for (uint32_t i = 0; i < N; ++i) {
        int32_t lbl = static_cast<int32_t>(i % 7);
        ed.InsertNode(lbl);
    }
    // High-degree hub at node 0 (tests GetOutEdge lastEdge->pos O(d^2) fix)
    for (uint32_t j = 1; j <= HUB_DEG; ++j) {
        int32_t elbl = static_cast<int32_t>(j % 5);
        ed.InsertEdge(0, j, elbl);
    }
    // Nodes 1..N-2 have out-degree 0 (tests OutEdgeCount lastNode O(N^2) fix on sinks)
    // Last node N-1 has 1 edge (leaves lastNode at N-1 before ARGraph constructor runs)
    int32_t tail_elbl = 3;
    ed.InsertEdge(N - 1, 0, tail_elbl);

    auto t0 = std::chrono::steady_clock::now();
    ARGraph<int32_t, int32_t> g(&ed);
    auto t1 = std::chrono::steady_clock::now();
    double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    REQUIRE(g.NodeCount() == N);
    REQUIRE(g.OutEdgeCount(0) == HUB_DEG);
    REQUIRE(g.OutEdgeCount(1) == 0);
    REQUIRE(g.OutEdgeCount(N - 1) == 1);
    REQUIRE(g.GetNodeAttr(N - 1) == static_cast<int32_t>((N - 1) % 7));
    REQUIRE(g.GetEdgeAttr(0, HUB_DEG) == static_cast<int32_t>(HUB_DEG % 5));
    REQUIRE(g.GetEdgeAttr(N - 1, 0) == 3);
    // With O(N^2) + O(d^2) bugs this takes >5000ms; fixed takes <150ms even under ASan
    REQUIRE(elapsed_ms < 2000.0);
    std::cout << "[PASS] test_argedit_linear_scaling (" << elapsed_ms << " ms)" << std::endl;
}

// 2. Regression test for ARGEdit(ARGraph&) and ARGEdit(ARGLoader&) constructors
void test_argedit_copy_constructors() {
    MemoryARGLoader<int32_t, int32_t> mem({10, 20, 30}, {0, 1, 2}, {1, 2, 0}, {1, 2, 3});
    ARGraph<int32_t, int32_t> g1(&mem);

    ARGEdit<int32_t, int32_t> from_graph(g1);
    ARGraph<int32_t, int32_t> g2(&from_graph);
    REQUIRE(g2.NodeCount() == 3);
    REQUIRE(g2.OutEdgeCount() == 3);
    REQUIRE(g2.GetEdgeAttr(0, 1) == 1);
    REQUIRE(g2.GetEdgeAttr(1, 2) == 2);
    REQUIRE(g2.GetEdgeAttr(2, 0) == 3);

    ARGEdit<int32_t, int32_t> from_loader(mem);
    ARGraph<int32_t, int32_t> g3(&from_loader);
    REQUIRE(g3.NodeCount() == 3);
    REQUIRE(g3.OutEdgeCount() == 3);
    REQUIRE(g3.GetNodeAttr(2) == 30);
    REQUIRE(g3.GetEdgeAttr(2, 0) == 3);
    std::cout << "[PASS] test_argedit_copy_constructors" << std::endl;
}

// 3. Regression test for StreamARGLoader (<sstream> replacement) & FastStreamARGLoader
void test_stream_loaders() {
    const std::string grf =
        "# comment header\n"
        "3\n"
        "0 10\n"
        "1 20\n"
        "2 30\n"
        "1\n"
        "0 1 7\n"
        "1\n"
        "1 2 8\n"
        "0\n";

    std::istringstream ss1(grf);
    StreamARGLoader<int32_t, int32_t> sl(ss1);
    ARGraph<int32_t, int32_t> g1(&sl);
    REQUIRE(g1.NodeCount() == 3);
    REQUIRE(g1.GetNodeAttr(1) == 20);
    REQUIRE(g1.GetEdgeAttr(0, 1) == 7);
    REQUIRE(g1.GetEdgeAttr(1, 2) == 8);

    std::istringstream ss2(grf);
    FastStreamARGLoader<int32_t, int32_t> fsl(ss2);
    ARGraph<int32_t, int32_t> g2(&fsl);
    REQUIRE(g2.NodeCount() == 3);
    REQUIRE(g2.GetNodeAttr(2) == 30);
    REQUIRE(g2.GetEdgeAttr(0, 1) == 7);
    REQUIRE(g2.GetEdgeAttr(1, 2) == 8);

    // Regression: EdgeStreamARGLoader previously hardcoded Empty instead of Edge
    std::istringstream ss3("# edge list (1-indexed)\n1 2\n2 3\n");
    EdgeStreamARGLoader<int32_t, int32_t> esl(ss3, false, true);
    ARGraph<int32_t, int32_t> g3(&esl);
    REQUIRE(g3.NodeCount() == 3);
    REQUIRE(g3.OutEdgeCount() == 2);
    std::cout << "[PASS] test_stream_loaders" << std::endl;
}

// 4. Regression test for Error.hpp throwing std::runtime_error instead of UB/exit(1)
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

// 5 & 6. Regression test for VF3SubState alloc-dealloc mismatch & VF3LightSubState share_count leak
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

// 7. Regression test for VF3NodeSorter / RINodeSorter leaks, empty graphs, and disconnected patterns
void test_sorters_empty_and_disconnected() {
    // Empty pattern
    MemoryARGLoader<int32_t, int32_t> empty_l({}, {}, {}, {});
    MemoryARGLoader<int32_t, int32_t> targ_l({0, 0, 0, 0, 0}, {0, 2}, {1, 3}, {1, 1});
    ARGraph<int32_t, int32_t> empty_g(&empty_l), targ(&targ_l);

    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> vf3s(&targ);
    REQUIRE(vf3s.SortNodes(&empty_g).empty());
    RINodeSorter<int32_t, int32_t> ris;
    REQUIRE(ris.SortNodes(&empty_g).empty());

    // Disconnected pattern: edge 0->1, edge 2->3, isolated node 4
    MemoryARGLoader<int32_t, int32_t> disc_l({0, 0, 0, 0, 0}, {0, 2}, {1, 3}, {1, 1});
    ARGraph<int32_t, int32_t> disc(&disc_l);

    auto ord_vf3 = vf3s.SortNodes(&disc);
    REQUIRE(ord_vf3.size() == 5);
    std::set<nodeID_t> s1(ord_vf3.begin(), ord_vf3.end());
    REQUIRE(s1.size() == 5);

    auto ord_ri = ris.SortNodes(&disc);
    REQUIRE(ord_ri.size() == 5);
    std::set<nodeID_t> s2(ord_ri.begin(), ord_ri.end());
    REQUIRE(s2.size() == 5);

    // Full matching on disconnected pattern: 2 ways to map the two disjoint edges
    size_t cnt = run_all_engines(disc, targ, false, true, 2);
    REQUIRE(cnt == 2);
    std::cout << "[PASS] test_sorters_empty_and_disconnected" << std::endl;
}

// 8. Regression test for NodeClassifier inherited classmap collision & classes_count OOB
void test_node_classifier_unseen_pattern_labels() {
    MemoryARGLoader<int32_t, int32_t> tl({10, 11, 10, 11}, {0, 1, 2, 3}, {1, 2, 3, 0}, {1, 1, 1, 1});
    // Pattern has labels 99 and 100 that do NOT exist in target (plus shared label 10)
    MemoryARGLoader<int32_t, int32_t> pl({10, 99, 100}, {0, 1}, {1, 2}, {1, 1});
    ARGraph<int32_t, int32_t> targ(&tl), patt(&pl);

    NodeClassifier<int32_t, int32_t> targ_cls(&targ);
    NodeClassifier<int32_t, int32_t> patt_cls(&patt, targ_cls);

    REQUIRE(targ_cls.CountClasses() == 2);
    REQUIRE(patt_cls.CountClasses() == 4); // Must be 4, NOT 2 with collisions!

    auto ct = targ_cls.GetClasses();
    auto cp = patt_cls.GetClasses();
    REQUIRE(cp[0] == ct[0]);       // label 10 matches target's class for 10
    REQUIRE(cp[1] >= 2);           // label 99 must not collide with classes 0 or 1
    REQUIRE(cp[2] >= 2);           // label 100 must not collide with classes 0 or 1
    REQUIRE(cp[1] != cp[2]);       // labels 99 and 100 must have distinct classes

    // Running all engines with unseen pattern labels must cleanly find 0 matches and no ASan OOB
    size_t cnt = run_all_engines(patt, targ, false, false, 2);
    REQUIRE(cnt == 0);
    std::cout << "[PASS] test_node_classifier_unseen_pattern_labels" << std::endl;
}

// 9. Regression test for ProbabilityStrategy edge cases (empty target, OOB degrees, unseen labels)
void test_probability_strategy_edge_cases() {
    MemoryARGLoader<int32_t, int32_t> empty_l({}, {}, {}, {});
    ARGraph<int32_t, int32_t> empty_g(&empty_l);
    {
        SubIsoNodeProbability<int32_t, int32_t> p_empty(&empty_g);
        IsoNodeProbability<int32_t, int32_t> p_iso_empty(&empty_g);
        UniformProbability<int32_t, int32_t> p_uni(&empty_g);
        REQUIRE(p_uni.GetProbability(&empty_g, 0) == 0.0);
    }

    // Target has max out-degree 1 and label 10; pattern has out-degree 2 and label 99
    MemoryARGLoader<int32_t, int32_t> tl({10, 10}, {0}, {1}, {0});
    MemoryARGLoader<int32_t, int32_t> pl({99, 10, 10}, {0, 0}, {1, 2}, {0, 0});
    ARGraph<int32_t, int32_t> targ(&tl), patt(&pl);

    IsoNodeProbability<int32_t, int32_t> iso_p(&targ);
    SubIsoNodeProbability<int32_t, int32_t> sub_p(&targ);
    REQUIRE(iso_p.GetProbability(&patt, 0) == 0.0);
    REQUIRE(sub_p.GetProbability(&patt, 0) == 0.0);
    std::cout << "[PASS] test_probability_strategy_edge_cases" << std::endl;
}

// 10. Regression test for MatchingVisitor virtual destructor & early stop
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
    // K3 in K5 has 5*4*3 = 60 matches; cap at 5 via MatchingVisitor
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
    MatchingEngine<S3> me(&vis, true, false);
    me.FindAllMatchings(s0);

    REQUIRE(vis.seen() == 5);
    REQUIRE(me.GetSolutionsCount() == 5);
    std::vector<MatchingSolution> sols;
    me.GetSolutions(sols);
    REQUIRE(sols.size() == 5);
    std::cout << "[PASS] test_matching_visitor_early_stop" << std::endl;
}

// 11. Regression test for VF3ParallelSubState edgeInduced copy & operator=
void test_vf3p_edge_induced_and_assignment() {
    // Pattern: 2-edge directed path 0->1->2 (no 0->2 edge)
    // Target: transitive triangle 0->1, 1->2, 0->2
    MemoryARGLoader<int32_t, int32_t> pl({0, 0, 0}, {0, 1}, {1, 2}, {0, 0});
    MemoryARGLoader<int32_t, int32_t> tl({0, 0, 0}, {0, 1, 0}, {1, 2, 2}, {0, 0, 0});
    ARGraph<int32_t, int32_t> patt(&pl), targ(&tl);

    // Node-induced: 0 matches (extra edge 0->2 in target)
    REQUIRE(run_all_engines(patt, targ, false, true, 4) == 0);
    // Edge-induced: 1 match (0->0, 1->1, 2->2)
    REQUIRE(run_all_engines(patt, targ, true, true, 4) == 1);

    // Also test VF3ParallelSubState::operator= explicitly
    NodeClassifier<int32_t, int32_t> tc(&targ), pc(&patt, tc);
    auto cp = pc.GetClasses(), ct = tc.GetClasses();
    VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);
    using SP = VF3ParallelSubState<int32_t, int32_t, int32_t, int32_t>;
    SP a(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), true);
    SP b(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), false);
    b = a; // Previously called .empty() instead of clearing and dropped edgeInduced!
    ParallelMatchingEngine<SP> mep(2, true, false, -1);
    mep.FindAllMatchings(b);
    REQUIRE(mep.GetSolutionsCount() == 1);
    std::cout << "[PASS] test_vf3p_edge_induced_and_assignment" << std::endl;
}

// 12. Regression test for ParallelMatchingEngine thread safety, ResetSolutionCounter, and virtual ~MatchingEngine
void test_vf3p_thread_safety_and_reset() {
    // K3 in K7: 7 * 6 * 5 = 210 directed matches across 4 threads with storeSolutions=true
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
    // Hold via base MatchingEngine* to verify virtual destructor cleans up globalStateStack!
    MatchingEngine<SP>* me = new ParallelMatchingEngine<SP>(4, true, false, -1);
    for (int rep = 0; rep < 5; ++rep) {
        me->ResetSolutionCounter();
        SP s0(&patt, &targ, cp.data(), ct.data(), pc.CountClasses(), sorted.data(), false);
        me->FindAllMatchings(s0);
        REQUIRE(me->GetSolutionsCount() == 210);
        std::vector<MatchingSolution> sols;
        me->GetSolutions(sols);
        REQUIRE(sols.size() == 210); // Would accumulate to 420, 630... without solutions.clear()
    }
    delete me;
    std::cout << "[PASS] test_vf3p_thread_safety_and_reset" << std::endl;
}

// 13. Regression test for edge-labeled matching (directed & undirected)
void test_edge_labels_all_engines() {
    // Target has two triangles: (0,1,2) with edge labels (1,2,3) and (3,4,5) with (1,2,9)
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
    REQUIRE(run_all_engines(pattu, targu, false, true, 4) == 2); // (0,1,2) and (3,2,1)
    std::cout << "[PASS] test_edge_labels_all_engines" << std::endl;
}

int main() {
    test_argedit_linear_scaling();
    test_argedit_copy_constructors();
    test_stream_loaders();
    test_error_throws_exception();
    test_vf3_and_vf3l_repeated_no_leaks();
    test_sorters_empty_and_disconnected();
    test_node_classifier_unseen_pattern_labels();
    test_probability_strategy_edge_cases();
    test_matching_visitor_early_stop();
    test_vf3p_edge_induced_and_assignment();
    test_vf3p_thread_safety_and_reset();
    test_edge_labels_all_engines();
    std::cout << "ALL 12 TEST SUITES PASSED!" << std::endl;
    return 0;
}
