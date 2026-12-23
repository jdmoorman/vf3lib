#include <algorithm>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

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
#include "loaders/FastStreamARGLoader.hpp"
#include "loaders/MemoryARGLoader.hpp"
#include "parallel/ParallelMatchingEngineWLS.hpp"

using namespace vflib;

struct BenchRow {
    std::string name;
    size_t count = 0;
    double median_ms = 0.0;
};

template <typename Fn>
double measure_median_ms(Fn&& fn, int min_runs = 5, double min_total_ms = 80.0, int max_runs = 200) {
    // Warmup
    fn();
    std::vector<double> samples;
    double total = 0.0;
    for (int i = 0; i < max_runs; ++i) {
        auto t0 = std::chrono::steady_clock::now();
        fn();
        auto t1 = std::chrono::steady_clock::now();
        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        samples.push_back(ms);
        total += ms;
        if (i + 1 >= min_runs && total >= min_total_ms) break;
    }
    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

template <typename Node, typename Edge>
void bench_engines_on_pair(const std::string& label,
                           ARGraph<Node, Edge>& patt,
                           ARGraph<Node, Edge>& targ,
                           int threads,
                           std::vector<BenchRow>& rows,
                           int min_runs = 5,
                           double min_total_ms = 80.0) {
    FastCheck<Node, Node, Edge, Edge> fc(&patt, &targ);
    if (!fc.CheckSubgraphIsomorphism()) {
        throw std::runtime_error("Unexpected FastCheck failure on " + label);
    }

    NodeClassifier<Node, Edge> targ_cls(&targ);
    NodeClassifier<Node, Edge> patt_cls(&patt, targ_cls);
    auto cp = patt_cls.GetClasses();
    auto ct = targ_cls.GetClasses();
    uint32_t classes_count = patt_cls.CountClasses();

    VF3NodeSorter<Node, Edge, SubIsoNodeProbability<Node, Edge>> sorter(&targ);
    auto sorted = sorter.SortNodes(&patt);

    // 1. VF3
    size_t c3 = 0;
    double t3 = measure_median_ms([&]() {
        using S = VF3SubState<Node, Node, Edge, Edge>;
        S s0(&patt, &targ, cp.data(), ct.data(), classes_count, sorted.data(), false);
        MatchingEngine<S> me(false);
        me.FindAllMatchings(s0);
        c3 = me.GetSolutionsCount();
    }, min_runs, min_total_ms);
    rows.push_back({label + "/vf3", c3, t3});

    // 2. VF3L
    size_t cl = 0;
    double tl = measure_median_ms([&]() {
        using S = VF3LightSubState<Node, Node, Edge, Edge>;
        S s0(&patt, &targ, cp.data(), ct.data(), classes_count, sorted.data(), false);
        MatchingEngine<S> me(false);
        me.FindAllMatchings(s0);
        cl = me.GetSolutionsCount();
    }, min_runs, min_total_ms);
    rows.push_back({label + "/vf3l", cl, tl});

    // 3. VF3P (WLS)
    size_t cp_cnt = 0;
    double tp = measure_median_ms([&]() {
        using S = VF3ParallelSubState<Node, Node, Edge, Edge>;
        S s0(&patt, &targ, cp.data(), ct.data(), classes_count, sorted.data(), false);
        ParallelMatchingEngineWLS<S> me(threads, false, -1, 3, 10);
        me.FindAllMatchings(s0);
        cp_cnt = me.GetSolutionsCount();
    }, min_runs, min_total_ms);
    rows.push_back({label + "/vf3p_" + std::to_string(threads) + "t", cp_cnt, tp});

    if (c3 != cl || c3 != cp_cnt) {
        std::ostringstream oss;
        oss << "Exactness mismatch on " << label << ": vf3=" << c3 << " vf3l=" << cl << " vf3p=" << cp_cnt;
        throw std::runtime_error(oss.str());
    }
}

ARGraph<int32_t, Empty> load_grf(const std::string& path) {
    std::ifstream in(path);
    if (!in.good()) throw std::runtime_error("Cannot open " + path);
    FastStreamARGLoader<int32_t, Empty> loader(in, false);
    return ARGraph<int32_t, Empty>(&loader);
}

ARGraph<int32_t, int32_t> make_clique(uint32_t n) {
    std::vector<int32_t> nl(n, 0);
    std::vector<nodeID_t> src, dst;
    std::vector<int32_t> el;
    src.reserve(n * (n - 1));
    dst.reserve(n * (n - 1));
    el.reserve(n * (n - 1));
    for (uint32_t i = 0; i < n; ++i)
        for (uint32_t j = 0; j < n; ++j)
            if (i != j) {
                src.push_back(i);
                dst.push_back(j);
                el.push_back(0);
            }
    MemoryARGLoader<int32_t, int32_t> loader(nl, src, dst, el);
    return ARGraph<int32_t, int32_t>(&loader);
}

void write_json(const std::string& path, const std::vector<BenchRow>& rows) {
    std::ofstream out(path);
    out << "{\n";
    for (size_t i = 0; i < rows.size(); ++i) {
        out << "  \"" << rows[i].name << "\": {\"count\": " << rows[i].count
            << ", \"median_ms\": " << std::fixed << std::setprecision(4) << rows[i].median_ms << "}"
            << (i + 1 < rows.size() ? "," : "") << "\n";
    }
    out << "}\n";
}

std::map<std::string, double> read_baseline_json(const std::string& path) {
    std::ifstream in(path);
    if (!in.good()) throw std::runtime_error("Cannot open baseline " + path);
    std::map<std::string, double> base;
    std::string line;
    while (std::getline(in, line)) {
        auto q1 = line.find('"');
        if (q1 == std::string::npos) continue;
        auto q2 = line.find('"', q1 + 1);
        if (q2 == std::string::npos) continue;
        std::string name = line.substr(q1 + 1, q2 - q1 - 1);
        auto mpos = line.find("\"median_ms\":");
        if (mpos == std::string::npos) continue;
        double val = std::stod(line.substr(mpos + 12));
        base[name] = val;
    }
    return base;
}

int main(int argc, char** argv) {
    std::string test_dir = "test";
    std::string json_out;
    std::string compare_path;
    double max_regression = 1.25;
    int threads = 4;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--test-dir" && i + 1 < argc) test_dir = argv[++i];
        else if (arg == "--json" && i + 1 < argc) json_out = argv[++i];
        else if (arg == "--compare" && i + 1 < argc) compare_path = argv[++i];
        else if (arg == "--threshold" && i + 1 < argc) max_regression = std::stod(argv[++i]);
        else if (arg == "--threads" && i + 1 < argc) threads = std::stoi(argv[++i]);
    }

    std::vector<BenchRow> rows;

    // 1. Loader benchmarks
    {
        const uint32_t N = 10000, E = 50000;
        std::mt19937 rng(7);
        std::vector<std::vector<std::pair<nodeID_t, int32_t>>> adj(N);
        for (uint32_t i = 0; i < E; ++i) {
            nodeID_t u = rng() % N, v = rng() % N;
            if (u != v) adj[u].push_back({v, static_cast<int32_t>(i % 5)});
        }
        std::ostringstream oss;
        oss << N << "\n";
        for (uint32_t i = 0; i < N; ++i) oss << i << " " << (i % 7) << "\n";
        for (uint32_t i = 0; i < N; ++i) {
            oss << adj[i].size() << "\n";
            for (const auto& pr : adj[i]) oss << i << " " << pr.first << " " << pr.second << "\n";
        }
        const std::string grf_data = oss.str();
        double ms = measure_median_ms([&]() {
            std::istringstream in(grf_data);
            FastStreamARGLoader<int32_t, int32_t> loader(in, false);
            ARGraph<int32_t, int32_t> g(&loader);
            (void)g.NodeCount();
        }, 3, 50.0, 15);
        rows.push_back({"load/faststream_10k_50kE", N, ms});
    }
    {
        const uint32_t N = 50000, E = 250000;
        std::mt19937 rng(42);
        std::vector<int32_t> nl(N);
        std::vector<nodeID_t> src(E), dst(E);
        std::vector<int32_t> el(E);
        for (uint32_t i = 0; i < N; ++i) nl[i] = i % 4;
        for (uint32_t i = 0; i < E; ++i) {
            src[i] = rng() % N;
            dst[i] = rng() % N;
            el[i] = i % 4;
        }
        double ms = measure_median_ms([&]() {
            MemoryARGLoader<int32_t, int32_t> loader(nl, src, dst, el);
            ARGraph<int32_t, int32_t> g(&loader);
            (void)g.NodeCount();
        }, 3, 50.0, 10);
        rows.push_back({"load/memory_50k_250kE", N, ms});
    }

    // 2. Bundled MIVIA graph benchmarks
    {
        auto p = load_grf(test_dir + "/si2_b03_m400_37.sub.grf");
        auto t = load_grf(test_dir + "/si2_b03_m400_37.grf");
        bench_engines_on_pair("mivia/si2_b03_m400_37", p, t, threads, rows);
    }
    {
        auto p = load_grf(test_dir + "/si2_b06m_m400_96.sub.grf");
        auto t = load_grf(test_dir + "/si2_b06m_m400_96.grf");
        bench_engines_on_pair("mivia/si2_b06m_m400_96", p, t, threads, rows);
    }
    {
        auto p = load_grf(test_dir + "/rand4.sub.grf");
        auto t = load_grf(test_dir + "/rand4.grf");
        bench_engines_on_pair("mivia/rand4", p, t, threads, rows, 3, 100.0);
    }

    // 3. High-solution-count stress tests (catches solCount/state-copy regressions)
    {
        auto k4 = make_clique(4), k10 = make_clique(10);
        bench_engines_on_pair("stress/k4_in_k10", k4, k10, threads, rows);
    }
    {
        auto k5 = make_clique(5), k11 = make_clique(11);
        bench_engines_on_pair("stress/k5_in_k11", k5, k11, threads, rows, 3, 100.0);
    }

    // 4. Edge-labeled synthetic property graph (N=5000, E=50000, 4-node diamond motif)
    {
        const uint32_t N = 5000, E = 50000;
        std::mt19937 rng(12345);
        std::vector<int32_t> nl(N), el(E);
        std::vector<nodeID_t> src(E), dst(E);
        for (uint32_t i = 0; i < N; ++i) nl[i] = (rng() % 10 < 6) ? 0 : 1;
        for (uint32_t i = 0; i < E; ++i) {
            src[i] = rng() % N;
            dst[i] = rng() % N;
            el[i] = (rng() % 10 < 6) ? 0 : 1;
        }
        MemoryARGLoader<int32_t, int32_t> tl(nl, src, dst, el);
        ARGraph<int32_t, int32_t> targ(&tl);
        MemoryARGLoader<int32_t, int32_t> pl({1, 1, 1, 1}, {0, 0, 1, 2, 1}, {1, 2, 3, 3, 2}, {1, 1, 1, 1, 1});
        ARGraph<int32_t, int32_t> patt(&pl);
        bench_engines_on_pair("propgraph/er5k_diamond", patt, targ, threads, rows);

        // 5. New feature benchmarks: symmetry breaking, Node-Cover counting, MCSP validation
        {
            auto k5 = make_clique(5), k11 = make_clique(11);
            NodeClassifier<int32_t, int32_t> tc(&k11), pc(&k5, tc);
            auto cp = pc.GetClasses(), ct = tc.GetClasses();
            VF3NodeSorter<int32_t, int32_t, SubIsoNodeProbability<int32_t, int32_t>> sorter(&k11);
            auto ord = sorter.SortNodes(&k5);
            size_t total_sym = 0;
            double ms = measure_median_ms([&]() {
                auto sym = ComputeSymmetryConstraints(&k5, ord);
                using SL = VF3LightSubState<int32_t, int32_t, int32_t, int32_t>;
                SL s0(&k5, &k11, cp.data(), ct.data(), pc.CountClasses(), ord.data(), false, &sym.sym_lt);
                MatchingEngine<SL> me(false);
                me.FindAllMatchings(s0);
                total_sym = me.GetSolutionsCount() * sym.aut_size;
            }, 5, 80.0);
            if (total_sym != 55440) throw std::runtime_error("k5_in_k11/vf3l_sym mismatch");
            rows.push_back({"stress/k5_in_k11/vf3l_sym", total_sym, ms});
        }
        {
            std::vector<int32_t> hnl(41, 0);
            std::vector<nodeID_t> hs, hd;
            std::vector<int32_t> hel;
            for (uint32_t i = 1; i <= 40; ++i) { hs.push_back(0); hd.push_back(i); hel.push_back(1); }
            MemoryARGLoader<int32_t, int32_t> htl(hnl, hs, hd, hel);
            ARGraph<int32_t, int32_t> hub(&htl);
            MemoryARGLoader<int32_t, int32_t> spl(
                std::vector<int32_t>(6, 0), {0, 0, 0, 0, 0}, {1, 2, 3, 4, 5}, {1, 1, 1, 1, 1});
            ARGraph<int32_t, int32_t> star5(&spl);
            size_t nc_cnt = 0;
            double ms = measure_median_ms([&]() {
                auto r = MatchNodeCoverMonomorphism(&star5, &hub, false);
                nc_cnt = static_cast<size_t>(r.total_count);
            }, 5, 50.0);
            if (nc_cnt != 78960960ULL) throw std::runtime_error("star5_hub40/nodecover mismatch");
            rows.push_back({"stress/star5_hub40/nodecover", nc_cnt, ms});
        }
        {
            size_t sig_cnt = 0;
            double ms = measure_median_ms([&]() {
                auto vr = ValidateCandidates(&patt, &targ, false, false);
                sig_cnt = vr.signal_nodes.size();
            }, 3, 50.0, 20);
            rows.push_back({"propgraph/er5k_diamond/mcsp", sig_cnt, ms});
        }
    }

    // Print results table
    std::cout << std::left << std::setw(34) << "Benchmark"
              << std::right << std::setw(10) << "Count"
              << std::setw(14) << "Median (ms)";
    std::map<std::string, double> baseline;
    bool has_base = !compare_path.empty();
    if (has_base) {
        baseline = read_baseline_json(compare_path);
        std::cout << std::setw(14) << "Base (ms)" << std::setw(10) << "Ratio";
    }
    std::cout << "\n" << std::string(has_base ? 82 : 58, '-') << "\n";

    bool regressed = false;
    for (const auto& r : rows) {
        std::cout << std::left << std::setw(34) << r.name
                  << std::right << std::setw(10) << r.count
                  << std::setw(14) << std::fixed << std::setprecision(3) << r.median_ms;
        if (has_base && baseline.count(r.name)) {
            double b = baseline[r.name];
            double ratio = (b > 0.0) ? (r.median_ms / b) : 1.0;
            std::cout << std::setw(14) << b << std::setw(9) << std::setprecision(2) << ratio << "x";
            // Ignore sub-millisecond timer jitter on tiny benchmarks (<1 ms)
            if (b >= 1.0 && ratio > max_regression) {
                std::cout << " [REGRESSION]";
                regressed = true;
            }
        }
        std::cout << "\n";
    }

    if (!json_out.empty()) {
        write_json(json_out, rows);
        std::cout << "Wrote benchmark JSON to " << json_out << "\n";
    }
    return regressed ? 1 : 0;
}
