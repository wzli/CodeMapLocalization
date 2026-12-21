/*
 * CodeMapLocalization v2 Map & Prefix-Bucketed Differential Index Generator.
 * Splits a Gabrić-Sawada DMLS YAML into disjoint S_X, S_Y (with n-bit guard gap),
 * emits core/src/cm2_map_index.c (packed bits + sorted positions + 10-bit prefix buckets),
 * and optionally renders a carrier-modulated binary PGM tile (B = S_X ^ S_Y, duty 0.625).
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unistd.h>
#include <vector>

static inline uint32_t diff_code_at(const std::vector<uint32_t>& seq, uint32_t pos, int n) {
    uint32_t idx = pos >> 5, off = pos & 31u, w = seq[idx] >> off;
    if (off + static_cast<uint32_t>(n) > 32u) w |= seq[idx + 1] << (32u - off);
    w &= (1u << n) - 1u;
    return (w ^ (w >> 1)) & ((1u << (n - 1)) - 1u);
}

static inline uint32_t reverse_bits(uint32_t x, int bits) {
    uint32_t r = 0;
    for (int i = 0; i < bits; ++i) { r = (r << 1) | (x & 1u); x >>= 1; }
    return r;
}

static uint64_t fnv1a_64(const std::string& s) {
    uint64_t h = 14695981039346656037ull;
    for (unsigned char c : s) { h ^= c; h *= 1099511628211ull; }
    return h;
}

static bool parse_yaml(const std::string& path, int& n, std::string& seq) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    n = 0; seq.clear();
    while (std::getline(in, line)) {
        if (line.rfind("word_length:", 0) == 0) n = std::atoi(line.c_str() + 12);
        else if (line.rfind("sequence:", 0) == 0) {
            size_t q1 = line.find('\''), q2 = line.rfind('\'');
            if (q1 != std::string::npos && q2 != std::string::npos && q2 > q1 + 1)
                seq = line.substr(q1 + 1, q2 - q1 - 1);
        }
    }
    return n >= 7 && n <= 21 && seq.size() >= static_cast<size_t>(3 * n);
}

static void save_carrier_pgm(const std::string& path, const std::string& sx, const std::string& sy,
                             int x0, int y0, int wc, int hc, int ppc, float duty) {
    wc = (wc <= 0 || wc > static_cast<int>(sx.size()) - x0) ? static_cast<int>(sx.size()) - x0 : wc;
    hc = (hc <= 0 || hc > static_cast<int>(sy.size()) - y0) ? static_cast<int>(sy.size()) - y0 : hc;
    const int img_w = wc * ppc, img_h = hc * ppc;
    const int dot_px = std::max(1, static_cast<int>(std::round(ppc * duty)));
    const int pad0 = (ppc - dot_px) / 2, pad1 = pad0 + dot_px;

    std::ofstream out(path, std::ios::binary);
    if (!out) { std::cerr << "Failed to open PGM: " << path << "\n"; std::exit(3); }
    out << "P5\n" << img_w << " " << img_h << "\n255\n";

    std::vector<uint8_t> row(static_cast<size_t>(img_w), 0);
    for (int cy = 0; cy < hc; ++cy) {
        int y_bit = sy[y0 + cy] - '0';
        for (int py = 0; py < ppc; ++py) {
            std::fill(row.begin(), row.end(), 0);
            if (py >= pad0 && py < pad1) {
                for (int cx = 0; cx < wc; ++cx) {
                    if ((sx[x0 + cx] - '0') ^ y_bit)
                        std::fill(row.data() + cx * ppc + pad0, row.data() + cx * ppc + pad1, 255);
                }
            }
            out.write(reinterpret_cast<const char*>(row.data()), img_w);
        }
    }
    std::cout << "Saved carrier code map: " << path << " (" << wc << "x" << hc << " cells, "
              << ppc << " px/cell -> " << img_w << "x" << img_h << " px, duty=" << duty << ")\n";
}

int main(int argc, char** argv) {
    std::string out_c = "cm2_map_index.c", out_pgm;
    int x0 = 0, y0 = 0, wc = 128, hc = 128, ppc = 16, opt;
    float duty = 0.625f;
    while ((opt = getopt(argc, argv, "o:m:x:y:w:h:p:d:")) != -1) {
        switch (opt) {
            case 'o': out_c = optarg; break;   case 'm': out_pgm = optarg; break;
            case 'x': x0 = std::atoi(optarg); break; case 'y': y0 = std::atoi(optarg); break;
            case 'w': wc = std::atoi(optarg); break; case 'h': hc = std::atoi(optarg); break;
            case 'p': ppc = std::atoi(optarg); break;
            case 'd': duty = std::strtof(optarg, nullptr); break;
            default:
                std::cerr << "Usage: map_gen [-o idx.c] [-m map.pgm] [-x 0] [-y 0] "
                             "[-w 128] [-h 128] [-p 16] [-d 0.625] <seq.yaml>\n";
                return 1;
        }
    }
    if (optind >= argc || !(duty > 0.1f && duty < 1.0f) || ppc < 2) {
        std::cerr << "Missing YAML or invalid duty/ppc.\n"; return 1;
    }

    int n = 0;
    std::string seq_str;
    if (!parse_yaml(argv[optind], n, seq_str) || seq_str.size() >= 65535u) {
        std::cerr << "Failed to parse YAML or sequence exceeds uint16_t range.\n"; return 1;
    }

    const int diff_bits = n - 1, prefix_bits = std::min(10, diff_bits);
    const int prefix_shift = diff_bits - prefix_bits;
    const size_t num_buckets = 1u << prefix_bits;
    const uint16_t seq_len = static_cast<uint16_t>(seq_str.size());
    const uint16_t x_len = static_cast<uint16_t>((seq_len - n) / 2);
    const uint16_t y_offset = static_cast<uint16_t>(x_len + n);
    const uint16_t y_len = static_cast<uint16_t>(seq_len - y_offset);

    const size_t num_words = (seq_len + 31u) / 32u;
    std::vector<uint32_t> packed(num_words + 1, 0);
    for (uint32_t i = 0; i < seq_len; ++i) {
        if (seq_str[i] == '1') packed[i >> 5] |= 1u << (i & 31u);
        else if (seq_str[i] != '0') { std::cerr << "Invalid bit at " << i << "\n"; return 2; }
    }

    std::vector<uint16_t> positions;
    positions.reserve(seq_len);
    for (uint16_t p = 0; p + n <= x_len; ++p) positions.push_back(p);
    for (uint16_t p = y_offset; p + n <= seq_len; ++p) positions.push_back(p);
    std::sort(positions.begin(), positions.end(), [&](uint16_t a, uint16_t b) {
        return diff_code_at(packed, a, n) < diff_code_at(packed, b, n);
    });

    std::vector<uint16_t> buckets(num_buckets + 1, 0);
    size_t pos_idx = 0;
    for (size_t b = 0; b < num_buckets; ++b) {
        buckets[b] = static_cast<uint16_t>(pos_idx);
        while (pos_idx < positions.size() && (diff_code_at(packed, positions[pos_idx], n) >> prefix_shift) == b)
            ++pos_idx;
    }
    buckets[num_buckets] = static_cast<uint16_t>(positions.size());

    // Exhaustive self-verification of bucketed lookup + orientation separation.
    auto lookup = [&](uint32_t dc) -> uint16_t {
        uint32_t b = dc >> prefix_shift;
        int32_t lo = buckets[b], hi = static_cast<int32_t>(buckets[b + 1]) - 1;
        while (lo <= hi) {
            int32_t mid = (lo + hi) >> 1;
            uint32_t mc = diff_code_at(packed, positions[mid], n);
            if (dc > mc) lo = mid + 1; else if (dc < mc) hi = mid - 1; else return positions[mid];
        }
        return 0xFFFFu;
    };
    for (uint16_t p : positions) {
        uint32_t dc = diff_code_at(packed, p, n);
        if (lookup(dc) != p || lookup(reverse_bits(dc, diff_bits)) != 0xFFFFu) {
            std::cerr << "VERIFY FAIL at pos " << p << "\n"; return 4;
        }
    }

    std::ofstream cfile(out_c);
    if (!cfile) { std::cerr << "Failed to open C output: " << out_c << "\n"; return 3; }
    cfile << "/* Auto-generated by map_gen (CodeMapLocalization v2) */\n#include \"cm2_index.h\"\n\n"
          << "const uint64_t CM2_MAP_ID = 0x" << std::hex << fnv1a_64(seq_str) << "ull;\n\n"
          << "static const uint32_t CM2_SEQUENCE[" << std::dec << (num_words + 1) << "] = {\n";
    for (size_t i = 0; i < num_words + 1; ++i) {
        if (i % 8 == 0) cfile << "    ";
        cfile << "0x" << std::hex << std::setw(8) << std::setfill('0') << packed[i] << "u,"
              << ((i % 8 == 7 || i == num_words) ? "\n" : " ");
    }
    cfile << "};\n\nstatic const uint16_t CM2_SORTED_POSITIONS[" << std::dec << positions.size() << "] = {\n";
    for (size_t i = 0; i < positions.size(); ++i) {
        if (i % 12 == 0) cfile << "    ";
        cfile << std::dec << positions[i] << "u," << ((i % 12 == 11 || i + 1 == positions.size()) ? "\n" : " ");
    }
    cfile << "};\n\nstatic const uint16_t CM2_PREFIX_BUCKETS[" << std::dec << (num_buckets + 1) << "] = {\n";
    for (size_t i = 0; i <= num_buckets; ++i) {
        if (i % 12 == 0) cfile << "    ";
        cfile << std::dec << buckets[i] << "u," << ((i % 12 == 11 || i == num_buckets) ? "\n" : " ");
    }
    cfile << "};\n\nconst Cm2MapIndex CM2_DEFAULT_INDEX = {\n"
          << "    .sequence = CM2_SEQUENCE, .sorted_positions = CM2_SORTED_POSITIONS,\n"
          << "    .prefix_buckets = CM2_PREFIX_BUCKETS, .sequence_length = " << seq_len << "u,\n"
          << "    .num_entries = " << positions.size() << "u, .x_length = " << x_len << "u,\n"
          << "    .y_offset = " << y_offset << "u, .y_length = " << y_len << "u,\n"
          << "    .word_length = " << n << "u, .prefix_bits = " << prefix_bits << "u,\n};\n";

    size_t flash_bytes = (num_words + 1) * 4 + positions.size() * 2 + (num_buckets + 1) * 2;
    std::cout << "Generated " << out_c << "\n  word_length  : " << n << " (diff_bits=" << diff_bits
              << ", prefix_bits=" << prefix_bits << ")\n  disjoint axes: X=" << x_len
              << " cells, Y=" << y_len << " cells\n  index entries: " << positions.size()
              << " (avg bucket size=" << std::fixed << std::setprecision(1)
              << (static_cast<double>(positions.size()) / num_buckets) << ")\n  flash total  : "
              << flash_bytes << " bytes (" << (flash_bytes / 1024.0) << " KB)\n  verify       : PASS\n";

    if (!out_pgm.empty()) {
        save_carrier_pgm(out_pgm, seq_str.substr(0, x_len), seq_str.substr(y_offset, y_len),
                         x0, y0, wc, hc, ppc, duty);
    }
    return 0;
}
