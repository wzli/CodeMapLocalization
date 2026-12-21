/*
 * Gabrić-Sawada (CPM 2024) Binary Orientable Sequence OS_2(m) -> DMLS(n = m + 1) generator.
 * Integrates D[i] = S[i] ^ S[i+1] so 4-way DMLS uniqueness {w, ~w, rev(w), ~rev(w)}
 * reduces identically to orientable-sequence uniqueness {d, rev(d)} of order m = n - 1.
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

static inline uint32_t reverse_bits(uint32_t x, int m) {
    uint32_t r = 0;
    for (int i = 0; i < m; ++i) { r = (r << 1) | (x & 1u); x >>= 1; }
    return r;
}

static inline uint32_t rotl_bits(uint32_t x, int m, uint32_t mask) {
    return ((x << 1) & mask) | (x >> (m - 1));
}

static uint64_t fnv1a_64(const std::string& s) {
    uint64_t h = 14695981039346656037ull;
    for (unsigned char c : s) { h ^= c; h *= 1099511628211ull; }
    return h;
}

struct DSU {
    std::vector<int> p, sz;
    explicit DSU(int n) : p(n), sz(n, 1) { std::iota(p.begin(), p.end(), 0); }
    int find(int x) { while (p[x] != x) x = p[x] = p[p[x]]; return x; }
    bool unite(int a, int b) {
        a = find(a); b = find(b);
        if (a == b) return false;
        if (sz[a] < sz[b]) std::swap(a, b);
        p[b] = a; sz[a] += sz[b];
        return true;
    }
};

struct BraceletCycle {
    uint32_t min_word = 0;
    int period = 0, pair_id = -1;
    bool symmetric = false, selected = false;
};

static std::string generate_orientable_sequence(int m) {
    const uint32_t N = 1u << m, mask = N - 1u, half = N >> 1;

    // 1. Partition {0,1}^m into Pure Cycling Register (PCR) necklace cycles.
    std::vector<int> word_to_cycle(N, -1);
    std::vector<BraceletCycle> cycles;
    cycles.reserve(N / m + 16);
    for (uint32_t w = 0; w < N; ++w) {
        if (word_to_cycle[w] != -1) continue;
        int cid = static_cast<int>(cycles.size()), period = 0;
        uint32_t cur = w, min_w = w;
        do {
            word_to_cycle[cur] = cid;
            min_w = std::min(min_w, cur);
            cur = rotl_bits(cur, m, mask);
            ++period;
        } while (cur != w);
        cycles.push_back({min_w, period, -1, false, false});
    }
    const int num_cycles = static_cast<int>(cycles.size());

    // 2. Discard symmetric bracelets; canonically select min(N, rev(N)) per asymmetric bracelet.
    for (int c = 0; c < num_cycles; ++c) {
        int rc = word_to_cycle[reverse_bits(cycles[c].min_word, m)];
        cycles[c].pair_id = rc;
        if (rc == c)                                         cycles[c].symmetric = true;
        else if (cycles[c].min_word < cycles[rc].min_word)   cycles[c].selected = true;
    }

    // Build spanning tree of the largest connected component in the conjugate cycle-joining graph.
    auto build_component = [&](std::vector<uint32_t>& tree_alphas, std::vector<int>& in_giant) {
        DSU dsu(num_cycles);
        std::vector<int> comp_words(num_cycles, 0);
        for (int c = 0; c < num_cycles; ++c) if (cycles[c].selected) comp_words[c] = cycles[c].period;

        struct Edge { uint32_t alpha; int c0; };
        std::vector<Edge> edges;
        edges.reserve(num_cycles * 2);
        for (uint32_t a = 0; a < half; ++a) {
            int c0 = word_to_cycle[a], c1 = word_to_cycle[a | half];
            if (c0 == c1 || !cycles[c0].selected || !cycles[c1].selected) continue;
            int r0 = dsu.find(c0), r1 = dsu.find(c1);
            if (r0 != r1) {
                int wsum = comp_words[r0] + comp_words[r1];
                dsu.unite(r0, r1);
                comp_words[dsu.find(r0)] = wsum;
                edges.push_back({a, c0});
            }
        }

        int best_root = -1, best_words = 0;
        for (int c = 0; c < num_cycles; ++c) {
            if (!cycles[c].selected) continue;
            int r = dsu.find(c);
            if (comp_words[r] > best_words) { best_words = comp_words[r]; best_root = r; }
        }
        in_giant.assign(num_cycles, 0);
        tree_alphas.clear();
        if (best_root < 0) return 0;
        for (int c = 0; c < num_cycles; ++c) {
            if (cycles[c].selected && dsu.find(c) == best_root) in_giant[c] = 1;
        }
        for (const auto& e : edges) if (dsu.find(e.c0) == best_root) tree_alphas.push_back(e.alpha);
        return best_words;
    };

    std::vector<uint32_t> tree_alphas;
    std::vector<int> in_giant;
    int giant_words = build_component(tree_alphas, in_giant);

    // 3. Flip disconnected asymmetric bracelets whose reversed orientation touches the giant component.
    for (bool improved = true; improved; ) {
        improved = false;
        std::vector<int> touches(num_cycles, 0);
        for (uint32_t a = 0; a < half; ++a) {
            int c0 = word_to_cycle[a], c1 = word_to_cycle[a | half];
            if (in_giant[c0] && !cycles[c1].symmetric && !cycles[c1].selected && !in_giant[cycles[c1].pair_id])
                touches[c1] = 1;
            if (in_giant[c1] && !cycles[c0].symmetric && !cycles[c0].selected && !in_giant[cycles[c0].pair_id])
                touches[c0] = 1;
        }
        for (int c = 0; c < num_cycles; ++c) {
            if (touches[c] && !in_giant[cycles[c].pair_id] && cycles[cycles[c].pair_id].selected) {
                cycles[cycles[c].pair_id].selected = false;
                cycles[c].selected = true;
                improved = true;
            }
        }
        if (improved) giant_words = build_component(tree_alphas, in_giant);
    }
    if (giant_words == 0) return "";

    // 4. Swap PCR successors on spanning-tree edges and walk the joined Hamiltonian cycle.
    std::vector<uint32_t> succ(N);
    for (uint32_t w = 0; w < N; ++w) succ[w] = rotl_bits(w, m, mask);
    for (uint32_t a : tree_alphas) std::swap(succ[a], succ[a | half]);

    uint32_t start = 0;
    for (int c = 0; c < num_cycles; ++c) if (in_giant[c]) { start = cycles[c].min_word; break; }

    std::string diff;
    diff.reserve(giant_words + m - 1);
    uint32_t cur = start;
    for (int step = 0; step < giant_words; ++step) {
        cur = succ[cur];
        diff.push_back((cur & 1u) ? '1' : '0');
    }
    if (cur != start) { std::cerr << "INTERNAL ERROR: cycle did not close\n"; std::exit(2); }
    for (int i = 0; i < m - 1; ++i) diff.push_back(diff[i]); // linearize cyclic windows
    return diff;
}

static bool verify_dmls(const std::string& seq, int n) {
    const uint32_t N = 1u << n, mask = N - 1u;
    std::vector<uint8_t> seen(N, 0);
    uint32_t w = 0;
    for (size_t i = 0; i < seq.size(); ++i) {
        w = ((w << 1) & mask) | static_cast<uint32_t>(seq[i] - '0');
        if (static_cast<int>(i) < n - 1) continue;
        uint32_t iw = (~w) & mask, rw = reverse_bits(w, n), irw = (~rw) & mask;
        if (w == rw || w == irw || seen[w] || seen[iw] || seen[rw] || seen[irw]) {
            std::cerr << "VERIFY FAIL at pos " << (i - n + 1) << "\n";
            return false;
        }
        seen[w] = seen[iw] = seen[rw] = seen[irw] = 1;
    }
    return true;
}

int main(int argc, char** argv) {
    if (argc < 2) { std::cerr << "Usage: seq_gen <word_length n (7..21)> [output_yaml]\n"; return 1; }
    int n = std::atoi(argv[1]);
    if (n < 7 || n > 21) { std::cerr << "word_length n must be in [7, 21]\n"; return 1; }

    auto t0 = std::chrono::steady_clock::now();
    std::string diff = generate_orientable_sequence(n - 1);
    std::string seq;
    seq.reserve(diff.size() + 1);
    int bit = 0;
    seq.push_back('0');
    for (char c : diff) { bit ^= (c - '0'); seq.push_back(bit ? '1' : '0'); }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    if (seq.size() < static_cast<size_t>(n) || !verify_dmls(seq, n)) return 2;

    size_t n_win = seq.size() - static_cast<size_t>(n) + 1;
    double eff = 100.0 * static_cast<double>(n_win) / static_cast<double>(1u << (n - 2));
    size_t axis_len = (seq.size() - static_cast<size_t>(n)) / 2;
    std::cout << "Gabrić-Sawada OS_2(" << (n - 1) << ") -> DMLS(" << n << ")\n"
              << "  sequence_length : " << seq.size() << " bits\n"
              << "  unique_windows  : " << n_win << " (" << std::fixed << std::setprecision(2)
              << eff << "% of 2^(n-2) asymptotic bound)\n"
              << "  disjoint X, Y   : " << axis_len << " x " << axis_len << " cells\n"
              << "  generation_time : " << ms << " ms\n"
              << "  exhaustive_check: PASS (all 4 symmetries verified)\n";

    if (argc >= 3) {
        std::ofstream out(argv[2]);
        if (!out) { std::cerr << "Failed to open: " << argv[2] << "\n"; return 3; }
        out << "word_length: " << n << "\ndiff_order: " << (n - 1)
            << "\nsequence_length: " << seq.size()
            << "\nsequence_hash: 0x" << std::hex << fnv1a_64(seq) << std::dec
            << "\nsequence: '" << seq << "'\n";
        std::cout << "  saved_to        : " << argv[2] << "\n";
    }
    return 0;
}
