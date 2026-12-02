/*
 * nextpnr-himbaechel uarch for the Renesas SLG47910 (ForgeFPGA).
 *
 * The chipdb (slg47910_gen.py) is the vendor's routing graph with the 140 L0
 * logic sites (four slices of a LUT6, two flip-flops and a bit of the carry
 * chain), the 184 L6 pads and the four dedicated clock inputs as bels. This
 * file is what nextpnr does with it:
 *
 *   pack       pads, clock inputs and the PLL's controls from the ports and a
 *              pin file, a BRAM (SLG_BRAM) as the pins of a slice it takes,
 *              the synthesiser's LUTs and flip-flops as SLG_LUT and
 *              SLG_FF, a LUT with its single flip-flop as one cluster,
 *              constants as LUTs, CARRY4 chains as one cluster of carry bits
 *              up a column, a MUXF7 or a MUXF8 as one cluster with the LUTs
 *              it takes, two LUTs of five inputs in all as one slice's two
 *              halves
 *   validity   the flip-flops of a site share one enable and one reset; a
 *              site's four I5 pins bring in at most four nets; as many
 *              slices of a site in use as the design needs (two while its
 *              logic fits in the sites with room to spare, up to four), but
 *              where a carry chain fills it
 *   postRoute  what the bitstream tools take: where every cell sits and what
 *              each net's route is, as JSON (placement.json, routing.json),
 *              in the names of the chipdb, which the bitstream tools
 *              (hb_emit.py) turn into the graph's node ids and the sites'
 *              coordinates
 *
 * The memory sites are logic sites here: no LUT RAM yet.
 */

#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <tuple>

#include "himbaechel_api.h"
#include "himbaechel_helpers.h"
#include "log.h"
#include "nextpnr.h"
#include "placer_heap.h"
#include "timing.h"
#include "util.h"

#define GEN_INIT_CONSTIDS
#define HIMBAECHEL_CONSTIDS "uarch/slg47910/constids.inc"
#define HIMBAECHEL_UARCH slg47910
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

namespace {

constexpr int GRID = 32;
constexpr int FF_Z = 4;      // a slice's flip-flop sits 4 above its LUT
constexpr int CARRY_Z = 8;   // and its bit of the carry chain 8 above
constexpr int OFF_Z = 12;    // and its second flip-flop (OXQ) 12 above
constexpr int MUXF_Z = 16;   // the site's F7A, F7C and F8 (gen)
constexpr int LUTL_Z = 20;   // a slice's lower half, a LUT of its own
constexpr int RAM_Z = 24;    // distributed RAM on a memory (L1 / RBB6M) site
// The slice whose XI selects each wide mux, and whose xMUX pin it leaves by.
constexpr int MUXF_SLICE[3] = {0, 2, 1};
constexpr int CLKIN_Z = 100; // W0, N0, N1, W1, E0, E1

// The package's pads: GPIO name -> the vendor's name for its IOB, RBB_<row>_<col>.
const std::map<std::string, std::pair<int, int>> &gpio_names()
{
    static const std::map<std::string, std::pair<int, int>> t = {
            {"GPIO0", {0, 6}},    {"GPIO1", {0, 7}},    {"GPIO2", {0, 8}},    {"GPIO3", {0, 9}},    {"GPIO4", {0, 10}},
            {"GPIO5", {0, 22}},   {"GPIO6", {0, 23}},   {"GPIO7", {0, 24}},   {"GPIO8", {31, 27}},  {"GPIO9", {31, 26}},
            {"GPIO10", {31, 25}}, {"GPIO11", {31, 24}}, {"GPIO12", {31, 23}}, {"GPIO13", {31, 22}}, {"GPIO14", {31, 9}},
            {"GPIO15", {31, 8}},  {"GPIO16", {31, 6}},  {"GPIO17", {31, 5}},  {"GPIO18", {31, 4}},
    };
    return t;
}

int gpio_index(int row, int col)
{
    static const std::map<std::pair<int, int>, int> by_loc = [] {
        std::map<std::pair<int, int>, int> m;
        for (auto &[name, rc] : gpio_names())
            m[rc] = std::stoi(name.substr(4));
        return m;
    }();
    auto it = by_loc.find({row, col});
    return it == by_loc.end() ? -1 : it->second;
}

// The chip's own inputs the fabric drives through a pad's two outputs, by the
// vendor's names (its io planner's, app note AN-FG-006): the PLL's controls ->
// RBB_<row>_<col> and which output. The oscillator's enable, OSC_CTRL_EN, is
// a pad of its own, (0,25).
struct Control
{
    int row, col, out;
};
const std::map<std::string, Control> &bram_pins();
const std::map<std::string, Control> &control_names()
{
    static const std::map<std::string, Control> t = [] {
        std::map<std::string, Control> m = {{"PLL_REF_CLK_SELECTION", {0, 11, 0}},
                                            {"PLL_CTRL_BYPASS", {0, 11, 1}},
                                            {"PLL_CTRL_EN", {0, 18, 0}},
                                            {"PLL_CTRL_POSTDIV1[0]", {0, 19, 0}},
                                            {"PLL_CTRL_POSTDIV1[1]", {0, 19, 1}},
                                            {"PLL_CTRL_POSTDIV1[2]", {0, 20, 0}},
                                            {"PLL_CTRL_POSTDIV2[0]", {0, 20, 1}},
                                            {"PLL_CTRL_POSTDIV2[1]", {0, 21, 0}},
                                            {"PLL_CTRL_POSTDIV2[2]", {0, 21, 1}}};
        for (int k = 0; k < 12; k++)
            m["PLL_CTRL_FBDIV[" + std::to_string(k) + "]"] = {0, 12 + k / 2, k % 2};
        for (int k = 0; k < 6; k++)
            m["PLL_CTRL_REFDIV[" + std::to_string(k) + "]"] = {31, 19 + k / 2, k % 2};
        for (auto &[name, c] : bram_pins())
            if (name.find("RDATA") == std::string::npos)
                m[name] = c;
        return m;
    }();
    return t;
}

// What the chip states to the fabric at a pad of its own, by the vendor's
// names (app note AN-FG-019): RBB_<row>_<col> and which of the pad's two
// inputs. Its routes take them from that input's pin and nowhere else, and
// it writes nothing at the pad for them.
const std::map<std::string, Control> &status_names()
{
    static const std::map<std::string, Control> t = [] {
        std::map<std::string, Control> m = {{"PLL_LOCK", {0, 12, 1}}, {"OSC_READY", {0, 25, 0}}};
        for (auto &[name, c] : bram_pins())
            if (name.find("RDATA") != std::string::npos)
                m[name] = c;
        return m;
    }();
    return t;
}

// The BRAM's pins (datasheet 9.2, Table 12), by the names of GoConfigure's io
// planner, upper-cased as the pin file is read (BRAM0_NWEN, BRAM0_WDATA[3],
// ...): slice k's pin -> RBB_<row>_<col> and which output, or which input for
// RDATA. Read from the io planner of Vicharak's shrike_serv, which pins every
// pin of all eight slices and runs on a Shrike; slices 4-7 (south) are 0-3
// (north) with the column mirrored. Each write port's pins are a control's,
// held at a constant or routed; each RDATA bit a status's.
const std::map<std::string, Control> &bram_pins()
{
    static const std::map<std::string, Control> t = [] {
        // nWEN nWCLKEN nREN nRCLKEN RATIO[0..1] WDATA[0..7] WADDR[0..8] RADDR[0..8] RDATA[0..7]
        static const int north[4][40][3] = {
            {{0, 26, 0}, {0, 26, 1}, {0, 27, 0}, {0, 27, 1}, {0, 28, 0}, {0, 28, 1}, {1, 31, 1}, {1, 31, 0},
             {1, 30, 1}, {1, 30, 0}, {0, 31, 1}, {0, 31, 0}, {0, 30, 1}, {0, 30, 0}, {4, 30, 0}, {3, 31, 1},
             {3, 31, 0}, {3, 30, 1}, {3, 30, 0}, {2, 31, 1}, {2, 31, 0}, {2, 30, 1}, {2, 30, 0}, {6, 30, 1},
             {6, 30, 0}, {5, 31, 1}, {5, 31, 0}, {5, 30, 1}, {5, 30, 0}, {4, 31, 1}, {4, 31, 0}, {4, 30, 1},
             {1, 31, 1}, {1, 31, 0}, {1, 30, 1}, {1, 30, 0}, {0, 31, 1}, {0, 31, 0}, {0, 30, 1}, {0, 30, 0}},
            {{7, 30, 0}, {7, 30, 1}, {7, 31, 0}, {7, 31, 1}, {8, 30, 1}, {8, 30, 0}, {10, 31, 1}, {10, 31, 0},
             {10, 30, 1}, {10, 30, 0}, {9, 31, 1}, {9, 31, 0}, {9, 30, 1}, {9, 30, 0}, {13, 30, 0}, {12, 31, 1},
             {12, 31, 0}, {12, 30, 1}, {12, 30, 0}, {11, 31, 1}, {11, 31, 0}, {11, 30, 1}, {11, 30, 0}, {15, 30, 1},
             {15, 30, 0}, {14, 31, 1}, {14, 31, 0}, {14, 30, 1}, {14, 30, 0}, {13, 31, 1}, {13, 31, 0}, {13, 30, 1},
             {8, 31, 1}, {8, 31, 0}, {8, 30, 1}, {8, 30, 0}, {7, 31, 1}, {7, 31, 0}, {6, 31, 1}, {6, 31, 0}},
            {{15, 31, 0}, {15, 31, 1}, {16, 30, 0}, {16, 30, 1}, {16, 31, 1}, {16, 31, 0}, {19, 30, 1}, {19, 30, 0},
             {18, 31, 1}, {18, 31, 0}, {18, 30, 1}, {18, 30, 0}, {17, 31, 1}, {17, 31, 0}, {21, 31, 0}, {21, 30, 1},
             {21, 30, 0}, {20, 31, 1}, {20, 31, 0}, {20, 30, 1}, {20, 30, 0}, {19, 31, 1}, {19, 31, 0}, {23, 31, 1},
             {23, 31, 0}, {23, 30, 1}, {23, 30, 0}, {22, 31, 1}, {22, 31, 0}, {22, 30, 1}, {22, 30, 0}, {21, 31, 1},
             {15, 30, 1}, {15, 30, 0}, {14, 31, 1}, {14, 31, 0}, {14, 30, 1}, {14, 30, 0}, {13, 31, 1}, {13, 31, 0}},
            {{24, 31, 0}, {24, 31, 1}, {25, 30, 0}, {25, 30, 1}, {25, 31, 1}, {25, 31, 0}, {28, 30, 1}, {28, 30, 0},
             {27, 31, 1}, {27, 31, 0}, {27, 30, 1}, {27, 30, 0}, {26, 31, 1}, {26, 31, 0}, {30, 31, 0}, {30, 30, 1},
             {30, 30, 0}, {29, 31, 1}, {29, 31, 0}, {29, 30, 1}, {29, 30, 0}, {28, 31, 1}, {28, 31, 0}, {31, 28, 1},
             {31, 28, 0}, {31, 29, 1}, {31, 29, 0}, {31, 31, 1}, {31, 31, 0}, {31, 30, 1}, {31, 30, 0}, {30, 31, 1},
             {22, 30, 1}, {22, 30, 0}, {21, 31, 1}, {21, 31, 0}, {21, 30, 1}, {21, 30, 0}, {20, 31, 1}, {20, 31, 0}},
        };
        std::vector<std::string> names = {"NWEN", "NWCLKEN", "NREN", "NRCLKEN"};
        for (auto &[bus, width] : std::vector<std::pair<std::string, int>>{
                     {"RATIO", 2}, {"WDATA", 8}, {"WADDR", 9}, {"RADDR", 9}, {"RDATA", 8}})
            for (int i = 0; i < width; i++)
                names.push_back(bus + "[" + std::to_string(i) + "]");
        // WCLKINV, RCLKINV (a port's clock inverted: it takes the falling edge)
        // and PD (the slice powered down), which the io planner leaves out:
        // the placer's ram_def (EFLX1K_T40ULP_2P4KB.ram_def), whose pins of
        // every slice land on the 40 above, one offset a slice. PD is that
        // file's name; two slices' PDs share a pad.
        static const int more[4][3][3] = {{{0, 29, 0}, {0, 29, 1}, {6, 31, 0}},
                                          {{8, 31, 0}, {8, 31, 1}, {6, 31, 1}},
                                          {{17, 30, 0}, {17, 30, 1}, {24, 30, 0}},
                                          {{26, 30, 0}, {26, 30, 1}, {24, 30, 1}}};
        for (const char *name : {"WCLKINV", "RCLKINV", "PD"})
            names.push_back(name);
        std::map<std::string, Control> m;
        for (int k = 0; k < 8; k++)
            for (int i = 0; i < 43; i++) {
                const int *p = i < 40 ? north[k % 4][i] : more[k % 4][i - 40];
                m["BRAM" + std::to_string(k) + "_" + names[i]] = {p[0], k < 4 ? p[1] : 31 - p[1], p[2]};
            }
        return m;
    }();
    return t;
}

// Whether RBB_<row>_<col> is one of the BRAM's pads: those keep their bits in
// a layout of their own (emit_sdc.py).
bool is_bram_pad(int row, int col)
{
    static const std::set<std::pair<int, int>> pads = [] {
        std::set<std::pair<int, int>> s;
        for (auto &[name, c] : bram_pins())
            s.insert({c.row, c.col});
        return s;
    }();
    return pads.count({row, col});
}

// A BRAM block's clocks leave the fabric by a side's clock outputs (datasheet
// table 10: N out0 the north write clock, out1 its read clock; S the south's),
// each through a clock mux that takes one of the clock inputs: the pin file
// names an output port that carries a clock input's net. The vendor's builds
// set CLK_4..CLK_7 for N out0, N out1, S out0, S out1 (Kraken's design set
// bramctl: each side's write and read clock on the oscillator or on a
// loopback clock, every pair of them).
const std::map<std::string, int> &bram_clock_names()
{
    static const std::map<std::string, int> t = {
            {"BRAM_N_WCLK", 4}, {"BRAM_N_RCLK", 5}, {"BRAM_S_WCLK", 6}, {"BRAM_S_RCLK", 7}};
    return t;
}

struct ClockToken
{
    int z, domain;
    const char *side;
};
const std::map<std::string, ClockToken> &clock_tokens()
{
    static const std::map<std::string, ClockToken> t = {{"W0", {0, 0, "W"}}, {"N0", {1, 0, "N"}}, {"N1", {2, 1, "N"}},
                                                          {"W1", {3, 0, "W"}}, {"E0", {4, 1, "E"}}, {"E1", {5, 1, "E"}}};
    return t;
}

std::string json_escape(const std::string &s)
{
    std::string out;
    for (char c : s) {
        if (c == '\\' || c == '"')
            out += '\\', out += c;
        else if (c == '\n')
            out += "\\n";
        else if ((unsigned char)c < 0x20)
            out += ' ';
        else
            out += c;
    }
    return out;
}

struct SlgImpl : HimbaechelAPI
{
    po::options_description getUArchOptions() override
    {
        po::options_description specific("SLG47910 specific options");
        specific.add_options()("pins", po::value<std::string>(),
                               "pin file (PCF): `set_io [-nowarn] [-pullup no|yes|1x|2x] [-pullup_resistor 1x|2x] "
                               "[-drive 1x|2x] [-open_drain|-push_pull] <port> GPIO<n>|RBB_<row>_<col>|W0|W1|N0|N1|"
                               "OSC_CTRL_EN|<PLL control>|PLL_LOCK|OSC_READY|<BRAM pin>`, `set_frequency <net> <MHz>`");
        specific.add_options()("speed", po::value<std::string>(),
                               "the speed grade, a condition the vendor times under (its builds' when not given)");
        specific.add_options()("placement", po::value<std::string>(), "where to write the placement, as JSON");
        specific.add_options()("routing", po::value<std::string>(), "where to write the routing, as JSON");
        return specific;
    }

    void init_database(Arch *arch) override
    {
        init_uarch_constids(arch);
        arch->load_chipdb("slg47910/chipdb-slg47910.bin");
        // The speed grades are the vendor's conditions, the one its builds are
        // timed under first: the default (gen/slg47910_gen.py).
        std::string speed = arch->args.options.count("speed") ? arch->args.options.at("speed").as<std::string>()
                                                             : IdString(arch->chip_info->speed_grades[0].name).str(arch);
        arch->set_speed_grade(speed);
    }

    void init(Context *ctx) override
    {
        h.init(ctx);
        HimbaechelAPI::init(ctx);
        lut_m = ctx->get_cell_timing_idx(id_SLG_LUT_M);
        lutl_m = ctx->get_cell_timing_idx(id_SLG_LUTL_M);
        ff_timing = ctx->get_cell_timing_idx(id_SLG_FF);
        // The site each site's carry out goes on to: the far end of its CARRY pip.
        for (BelId bel : ctx->getBels()) {
            if (ctx->getBelType(bel) == id_SLG_RAM) {
                Loc at = ctx->getBelLocation(bel);
                memory_sites.push_back(at);
                memory_site_set.insert({at.x, at.y});
            }
            if (ctx->getBelType(bel) != id_SLG_CARRY || ctx->getBelLocation(bel).z != CARRY_Z + 3)
                continue;
            Loc at = ctx->getBelLocation(bel);
            for (PipId pip : ctx->getPipsDownhill(ctx->getBelPinWire(bel, id_CO)))
                if (IdString(chip_pip_info(ctx->chip_info, pip).type) == id_CARRY) {
                    Loc up = ctx->getPipLocation(pip);
                    site_above[{at.x, at.y}] = {up.x, up.y};
                }
        }
        std::set<std::pair<int, int>> above;
        for (auto &[below, up] : site_above)
            above.insert(up);
        for (auto &[below, up] : site_above)
            if (!above.count(below))
                column_foot = below;
    }

    std::string getDefaultRouter() const override { return "router2"; }

    // Every cell type at once, so a carry chain (the largest cluster) is
    // legalised before the LUTs and flip-flops fill the column it needs.
    void configurePlacerHeap(PlacerHeapCfg &cfg) override
    {
        cfg.placeAllAtOnce = true;
        cfg.chainRipup = true;
    }

    // Site pins sit away from their site and legal routes detour through
    // neighbouring switch boxes: nothing is outside a net's box.
    BoundingBox getRouteBoundingBox(WireId src, WireId dst) const override
    {
        return BoundingBox(0, 0, GRID - 1, GRID - 1);
    }
    delay_t estimateDelay(WireId src, WireId dst) const override { return 0; }

    // ---- packing ----

    struct IoConfig
    {
        int pullup = -1;     // -1 default (1x), 0 Hi-Z, 1 1x pull-up, 2 2x pull-up
        int drive = -1;      // -1 default (1x), 0 1x, 1 2x
        int open_drain = -1; // -1 default (push-pull), 0 push-pull, 1 open-drain
        bool any() const { return pullup >= 0 || drive >= 0 || open_drain >= 0; }
    };
    std::map<int, IoConfig> gpio_configs; // GPIO index 0..18 -> electrical config
    std::map<std::string, BelId> io_bels;
    std::map<std::string, std::string> clock_ports; // port -> token
    std::map<std::string, Control> control_ports;    // port -> the chip input it drives
    std::map<std::string, Control> status_ports;     // port -> the pad input the chip states it at
    struct Held
    {
        int x, y, out, value;
    };
    std::vector<Held> held_controls; // a control held at a constant: the pad holds it, nothing routes
    std::map<std::pair<int, int>, CellInfo *> control_cells; // (row, col) -> the pad cell of driven controls
    // port -> the clock mux of a BRAM clock it carries: a clock input's port,
    // or an output port that carries a clock input's net
    std::vector<std::pair<std::string, int>> bram_clock_ports;
    struct BramClock
    {
        int mux;
        std::string token;
    };
    std::vector<BramClock> bram_clocks; // a BRAM clock output and the clock input it takes
    std::set<char> bram_blocks;         // the BRAM blocks a design uses: N (slices 0-3), S (4-7)
    std::set<int> bram_slices;          // the BRAM slices taken: by the pin file's names, by SLG_BRAM cells
    bool has_pll_cell = false;
    std::map<const NetInfo *, std::string> extra_clock_nets; // SLG_PLL CLKOUT -> "W1"
    std::map<IdString, NetInfo *> iob_out_ff_clk;
    std::map<IdString, NetInfo *> iob_in_ff_clk;

    BelId iob_at(int row, int col, const std::string &where)
    {
        // The two numbers are the vendor's RBB_<row>_<col>: the pad is at x=col, y=row.
        BelId bel = ctx->getBelByLocation(Loc(col, row, 0));
        if (bel == BelId() || ctx->getBelType(bel) != id_SLG_IOB)
            log_error("slg47910: %s: (%d,%d) is not a pad\n", where.c_str(), row, col);
        return bel;
    }

    // The pin file is a PCF, as nextpnr's iCE40 reads it:
    //   set_io [-nowarn] <port> <pin>
    //   set_frequency <net> <MHz>
    // <pin> is a GPIO (GPIO<n>), any pad by the vendor's name (RBB_<row>_<col>), a clock input (W0, W1,
    // N0, N1), the oscillator's enable (OSC_CTRL_EN), a PLL control or status, or a BRAM pin or clock.
    // A port the design has not is a warning, none with -nowarn: a board's pin file may name them all.
    void read_pins()
    {
        if (!ctx->args.options.count("pins"))
            return;
        std::string path = ctx->args.options.at("pins").as<std::string>();
        std::ifstream f(path);
        if (!f)
            log_error("slg47910: cannot open the pin file %s\n", path.c_str());
        std::string line;
        int lineno = 0;
        std::set<std::tuple<int, int, int>> taken; // (row, col, output): -1 a whole pad
        std::set<std::string> ports;
        while (std::getline(f, line)) {
            lineno++;
            line = line.substr(0, line.find('#'));
            std::istringstream in(line);
            std::vector<std::string> words;
            for (std::string w; in >> w;)
                words.push_back(w);
            if (words.empty())
                continue;
            std::string at = path + ":" + std::to_string(lineno);
            const std::string &cmd = words[0];
            if (cmd == "set_frequency") {
                char *end = nullptr;
                float mhz = words.size() == 3 ? strtof(words[2].c_str(), &end) : 0;
                if (words.size() != 3 || end == words[2].c_str() || *end != 0 || mhz <= 0)
                    log_error("slg47910: %s: expected `set_frequency <net> <MHz>`\n", at.c_str());
                ctx->addClock(ctx->id(words[1]), mhz);
                continue;
            }
            if (cmd == "set_clk")
                log_error("slg47910: %s: set_clk is `set_io <port> %s` now (PCF)\n", at.c_str(),
                          words.size() > 2 ? words[2].c_str() : "W0");
            if (cmd != "set_io")
                log_error("slg47910: %s: expected set_io or set_frequency\n", at.c_str());
            bool nowarn = false;
            IoConfig iocfg;
            int pullup_res = -1;
            auto lower_str = [](std::string s) {
                for (auto &c : s)
                    c = tolower(c);
                return s;
            };
            std::vector<std::string> pos;
            for (size_t i = 1; i < words.size(); i++) {
                if (words[i][0] != '-') {
                    pos.push_back(words[i]);
                    continue;
                }
                if (words[i] == "-nowarn") {
                    nowarn = true;
                } else if (words[i] == "-open_drain") {
                    iocfg.open_drain = 1;
                } else if (words[i] == "-push_pull") {
                    iocfg.open_drain = 0;
                } else if (words[i] == "-pullup") {
                    if (i + 1 >= words.size())
                        log_error("slg47910: %s: -pullup needs an argument (no|yes|1x|2x)\n", at.c_str());
                    std::string v = lower_str(words[++i]);
                    if (v == "no" || v == "0" || v == "off" || v == "none" || v == "hiz" || v == "hi-z")
                        iocfg.pullup = 0;
                    else if (v == "yes" || v == "1" || v == "1x")
                        iocfg.pullup = 1;
                    else if (v == "2x")
                        iocfg.pullup = 2;
                    else
                        log_error("slg47910: %s: unknown -pullup value %s (expected no|yes|1x|2x)\n", at.c_str(),
                                  words[i].c_str());
                } else if (words[i] == "-pullup_resistor") {
                    if (i + 1 >= words.size())
                        log_error("slg47910: %s: -pullup_resistor needs an argument (1x|2x)\n", at.c_str());
                    std::string v = lower_str(words[++i]);
                    if (v == "1x" || v == "1")
                        pullup_res = 1;
                    else if (v == "2x" || v == "2")
                        pullup_res = 2;
                    else
                        log_error("slg47910: %s: unknown -pullup_resistor value %s (expected 1x|2x)\n", at.c_str(),
                                  words[i].c_str());
                } else if (words[i] == "-drive") {
                    if (i + 1 >= words.size())
                        log_error("slg47910: %s: -drive needs an argument (1x|2x)\n", at.c_str());
                    std::string v = lower_str(words[++i]);
                    if (v == "1x" || v == "1")
                        iocfg.drive = 0;
                    else if (v == "2x" || v == "2")
                        iocfg.drive = 1;
                    else
                        log_error("slg47910: %s: unknown -drive value %s (expected 1x|2x)\n", at.c_str(),
                                  words[i].c_str());
                } else {
                    log_warning("slg47910: %s: ignoring %s\n", at.c_str(), words[i].c_str());
                }
            }
            if (pullup_res >= 0) {
                if (iocfg.pullup == 0)
                    log_error("slg47910: %s: -pullup_resistor cannot be combined with -pullup no\n", at.c_str());
                iocfg.pullup = pullup_res;
            }
            if (pos.size() == 3 && isdigit(pos[1][0]) && isdigit(pos[2][0]))
                log_error("slg47910: %s: a pad by its row and column is RBB_%s_%s now\n", at.c_str(),
                          pos[1].c_str(), pos[2].c_str());
            if (pos.size() != 2)
                log_error("slg47910: %s: expected `set_io [options] <port> <pin>`\n", at.c_str());
            std::string port = pos[0], where = pos[1];
            for (auto &c : where)
                c = toupper(c);
            if (!ctx->ports.count(ctx->id(port)) || !ctx->ports.at(ctx->id(port)).net) {
                if (!nowarn)
                    log_warning("slg47910: %s: the design has no port %s\n", at.c_str(), port.c_str());
                continue;
            }
            if (!ports.insert(port).second)
                log_error("slg47910: %s: %s is constrained twice\n", at.c_str(), port.c_str());
            auto check_no_iocfg = [&]() {
                if (iocfg.any())
                    log_error("slg47910: %s: electrical options (-pullup/-drive/-open_drain) only apply to GPIO0-18, not %s\n",
                              at.c_str(), where.c_str());
            };
            if (clock_tokens().count(where)) {
                check_no_iocfg();
                // E0 and E1 take back a clock the fabric makes (pack_fabric_clocks)
                if (where[0] == 'E')
                    log_error("slg47910: %s: no clock input %s (W0, W1, N0 or N1)\n", at.c_str(), where.c_str());
                clock_ports[port] = where;
                continue;
            }
            int row, col;
            if (where.rfind("BRAM", 0) == 0)
                bram_blocks.insert(where[4] == '_' ? where[5] : where[4] < '4' ? 'N' : 'S');
            if (where.rfind("BRAM", 0) == 0 && isdigit(where[4]))
                bram_slices.insert(where[4] - '0');
            auto bclk = bram_clock_names().find(where);
            if (bclk != bram_clock_names().end()) {
                check_no_iocfg();
                if (!taken.insert({-1, bclk->second, 0}).second)
                    log_error("slg47910: %s: %s taken twice\n", at.c_str(), where.c_str());
                bram_clock_ports.push_back({port, bclk->second});
                continue;
            }
            auto gpio = gpio_names().find(where);
            auto control = control_names().find(where);
            if (control != control_names().end()) {
                check_no_iocfg();
                const Control &c = control->second;
                if (!taken.insert({c.row, c.col, c.out}).second || taken.count({c.row, c.col, -1}))
                    log_error("slg47910: %s: %s taken twice\n", at.c_str(), where.c_str());
                control_ports[port] = c;
                continue;
            }
            auto status = status_names().find(where);
            if (status != status_names().end()) {
                check_no_iocfg();
                // a pad's input, beside whatever drives its outputs (2 + the input)
                const Control &c = status->second;
                if (!taken.insert({c.row, c.col, 2 + c.out}).second)
                    log_error("slg47910: %s: %s taken twice\n", at.c_str(), where.c_str());
                status_ports[port] = c;
                continue;
            }
            char extra;
            if (where == "OSC_CTRL_EN")
                row = 0, col = 25;
            else if (gpio != gpio_names().end())
                row = gpio->second.first, col = gpio->second.second;
            else if (sscanf(where.c_str(), "RBB_%d_%d%c", &row, &col, &extra) != 2)
                log_error("slg47910: %s: no pin %s (GPIO<n>, RBB_<row>_<col>, W0, ...)\n", at.c_str(),
                          where.c_str());
            if (!taken.insert({row, col, -1}).second || taken.count({row, col, 0}) || taken.count({row, col, 1}))
                log_error("slg47910: %s: pad (%d,%d) taken twice\n", at.c_str(), row, col);
            if (iocfg.any()) {
                int gidx = gpio_index(row, col);
                if (gidx < 0)
                    log_error("slg47910: %s: electrical options only apply to GPIO0-18, not %s\n", at.c_str(),
                              where.c_str());
                gpio_configs[gidx] = iocfg;
            }
            io_bels[port] = iob_at(row, col, at);
        }
    }

    // The two clock domains: mux 8 feeds domain 0 (W0, W1 or N0), mux 9 domain
    // 1 (N1, or W0). The oscillator moves to domain 1 when the PLL or N0 takes
    // domain 0, as the vendor's build of a design on both W0 and W1 has it.
    int clock_domain(const std::string &token) const
    {
        std::set<std::string> used;
        for (auto &[port, t] : clock_ports)
            used.insert(t);
        if (has_pll_cell)
            used.insert("W1");
        bool zero = used.count("W1") || used.count("N0");
        if ((used.count("W1") && used.count("N0")) || (zero && used.count("W0") && used.count("N1")))
            log_error("slg47910: more clock inputs than the two clock domains hold\n");
        return token == "W0" && zero ? 1 : clock_tokens().at(token).domain;
    }

    // A chip control (the PLL's, a BRAM's) a net drives. Held at a constant
    // it is the pad's to hold (its own bits, as the vendor writes them): no
    // cell, no route. Driven, it is routed to the pad's first output (PAD) or
    // its second (OE); the two of a pad are one cell.
    void drive_control(const Control &c, NetInfo *net, const std::string &what,
                       std::vector<std::unique_ptr<CellInfo>> &made)
    {
        const CellInfo *driver = net->driver.cell;
        bool vcc = driver && driver->type == ctx->id("VCC"), gnd = driver && driver->type == ctx->id("GND");
        if (vcc || gnd) {
            held_controls.push_back({c.col, c.row, c.out, vcc ? 1 : 0});
            return;
        }
        CellInfo *&pad = control_cells[{c.row, c.col}];
        if (pad == nullptr) {
            auto cell = std::make_unique<CellInfo>(ctx, ctx->idf("$ctl_%d_%d", c.row, c.col), id_SLG_IOB);
            cell->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(iob_at(c.row, c.col, what)));
            cell->attrs[ctx->id("CONTROL")] = Property(1);
            pad = cell.get();
            made.push_back(std::move(cell));
        }
        IdString pin = c.out ? id_OE : id_PAD;
        pad->addInput(pin);
        pad->connectPort(pin, net);
        if (is_bram_pad(c.row, c.col))
            bram_ports.push_back({pad->name, pin, c, false});
    }

    // The clock input whose net a net is: a BRAM's clocks are clock inputs.
    std::string clock_token(const NetInfo *net, const std::string &what)
    {
        if (net != nullptr && extra_clock_nets.count(net))
            return extra_clock_nets.at(net);
        for (auto &[port, token] : clock_ports)
            if (net != nullptr && ctx->ports.count(ctx->id(port)) && ctx->ports.at(ctx->id(port)).net == net)
                return token;
        log_error("slg47910: %s carries no clock input's net: a BRAM clock is a clock input\n", what.c_str());
    }

    void scan_pll()
    {
        int n = 0;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_PLL)
                n++;
        if (n > 1)
            log_error("slg47910: %d SLG_PLL cells instantiated: the SLG47910 has only one PLL\n", n);
        has_pll_cell = (n == 1);
        if (!has_pll_cell)
            return;
        for (auto &[port, token] : clock_ports)
            if (token == "W1")
                log_error("slg47910: SLG_PLL cannot be combined with a manual W1 clock constraint on %s\n", port.c_str());
        for (auto &[port, c] : control_ports)
            if ((c.row == 0 && c.col >= 11 && c.col <= 21) || (c.row == 31 && c.col >= 19 && c.col <= 21))
                log_error("slg47910: SLG_PLL cannot be combined with manual PLL control constraint on %s\n",
                          port.c_str());
        for (auto &[port, c] : status_ports)
            if (c.row == 0 && c.col == 12 && c.out == 1)
                log_error("slg47910: SLG_PLL cannot be combined with manual PLL_LOCK constraint on %s\n", port.c_str());
    }

    void pack_pll(std::vector<std::unique_ptr<CellInfo>> &made,
                  std::vector<std::tuple<Control, NetInfo *, std::string>> &statuses)
    {
        CellInfo *pll = nullptr;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_PLL) {
                pll = ci.get();
                break;
            }
        if (pll == nullptr)
            return;
        std::string what = pll->name.str(ctx);
        int64_t fbdiv = param(pll, id_FBDIV, 40);
        int64_t refdiv = param(pll, id_REFDIV, 2);
        int64_t postdiv1 = param(pll, id_POSTDIV1, 4);
        int64_t postdiv2 = param(pll, id_POSTDIV2, 2);
        int64_t bypass = param(pll, id_BYPASS, 0);
        int64_t ref_sel = param(pll, id_REF_CLK_SEL, 0);
        // The datasheet's limits (3.3.3 PLL Specifications, 6.3.2 Signal Descriptions).
        if (fbdiv < 16 || fbdiv > 400)
            log_error("slg47910: %s: FBDIV=%lld out of range 16..400\n", what.c_str(), (long long)fbdiv);
        if (refdiv < 1 || refdiv > 63)
            log_error("slg47910: %s: REFDIV=%lld out of range 1..63\n", what.c_str(), (long long)refdiv);
        if (postdiv1 < 1 || postdiv1 > 7)
            log_error("slg47910: %s: POSTDIV1=%lld out of range 1..7\n", what.c_str(), (long long)postdiv1);
        if (postdiv2 < 1 || postdiv2 > 7)
            log_error("slg47910: %s: POSTDIV2=%lld out of range 1..7\n", what.c_str(), (long long)postdiv2);
        if (postdiv2 > postdiv1)
            log_error("slg47910: %s: POSTDIV1=%lld POSTDIV2=%lld: the datasheet does not accept a POSTDIV2 larger than "
                      "POSTDIV1; swap them\n",
                      what.c_str(), (long long)postdiv1, (long long)postdiv2);
        if (bypass < 0 || bypass > 1 || ref_sel < 0 || ref_sel > 1)
            log_error("slg47910: %s: BYPASS and REF_CLK_SEL must be 0 or 1\n", what.c_str());
        // From the oscillator (50 MHz) the frequencies are known; from GPIO2 they depend on its clock.
        double fout = 0;
        if (ref_sel == 0) {
            const double fin = 50.0, pfd = fin / refdiv, vco = pfd * fbdiv;
            fout = bypass ? fin : vco / (postdiv1 * postdiv2);
            if (!bypass) {
                if (pfd < 5.0)
                    log_error("slg47910: %s: 50 MHz / REFDIV=%lld is %.2f MHz, below the PLL's 5 MHz minimum\n",
                              what.c_str(), (long long)refdiv, pfd);
                if (vco < 500.0 || vco > 2000.0)
                    log_error("slg47910: %s: 50 MHz * FBDIV / REFDIV is %.1f MHz, outside the VCO's 500..2000 MHz\n",
                              what.c_str(), vco);
                if (fout < 10.0)
                    log_error("slg47910: %s: the PLL's clock would be %.2f MHz, below its 10 MHz minimum\n",
                              what.c_str(), fout);
            }
        } else if (!bypass) {
            log_info("slg47910: %s: the PLL takes its clock from GPIO2: make GPIO2's clock * FBDIV / REFDIV 500..2000 "
                     "MHz, and GPIO2's clock / REFDIV at least 5 MHz\n",
                     what.c_str());
        }

        auto hold_ctl = [&](const std::string &cname, int val) {
            const Control &c = control_names().at(cname);
            held_controls.push_back({c.col, c.row, c.out, val & 1});
        };
        hold_ctl("PLL_REF_CLK_SELECTION", int(ref_sel));
        hold_ctl("PLL_CTRL_BYPASS", int(bypass));
        for (int k = 0; k < 12; k++)
            hold_ctl("PLL_CTRL_FBDIV[" + std::to_string(k) + "]", int((fbdiv >> k) & 1));
        for (int k = 0; k < 6; k++)
            hold_ctl("PLL_CTRL_REFDIV[" + std::to_string(k) + "]", int((refdiv >> k) & 1));
        for (int k = 0; k < 3; k++) {
            hold_ctl("PLL_CTRL_POSTDIV1[" + std::to_string(k) + "]", int((postdiv1 >> k) & 1));
            hold_ctl("PLL_CTRL_POSTDIV2[" + std::to_string(k) + "]", int((postdiv2 >> k) & 1));
        }

        NetInfo *en = pll->getPort(id_EN);
        NetInfo *clkout = pll->getPort(id_CLKOUT);
        NetInfo *lock = pll->getPort(id_LOCK);
        for (IdString p : {id_EN, id_CLKOUT, id_LOCK})
            pll->disconnectPort(p);

        if (en != nullptr)
            drive_control(control_names().at("PLL_CTRL_EN"), en, what, made);
        else
            hold_ctl("PLL_CTRL_EN", 1);

        if (lock != nullptr)
            statuses.push_back({status_names().at("PLL_LOCK"), lock, what});

        if (clkout != nullptr) {
            auto cell = std::make_unique<CellInfo>(ctx, ctx->id("$clk_$pll"), id_SLG_CLKIN);
            cell->addOutput(id_PAD);
            cell->connectPort(id_PAD, clkout);
            const ClockToken &w1 = clock_tokens().at("W1");
            BelId bel = ctx->getBelByLocation(Loc(0, 0, CLKIN_Z + w1.z));
            cell->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(bel));
            cell->params[id_CLK_TOKEN] = Property(std::string("W1"));
            cell->params[id_CLK_SIDE] = Property(std::string(w1.side));
            cell->params[id_CLK_DOMAIN] = Property(clock_domain("W1"));
            extra_clock_nets[clkout] = "W1";
            made.push_back(std::move(cell));
            // Timed at the frequency it runs at, unless the pin file sets one (set_frequency).
            if (fout > 0 && clkout->clkconstr == nullptr) {
                ctx->addClock(clkout->name, float(fout));
                log_info("slg47910: %s: timing the PLL's clock %s at %.2f MHz\n", what.c_str(),
                         clkout->name.c_str(ctx), fout);
            }
        }
        log_info("slg47910: packed SLG_PLL %s (FBDIV=%lld REFDIV=%lld POSTDIV1=%lld POSTDIV2=%lld)\n", what.c_str(),
                 (long long)fbdiv, (long long)refdiv, (long long)postdiv1, (long long)postdiv2);
        ctx->cells.erase(pll->name);
    }

    // A BRAM side's clock outputs (muxes 4-7), each one clock input.
    std::map<int, std::string> side_clocks;
    bool side_fits(int mux, const std::string &token) const
    {
        return !side_clocks.count(mux) || side_clocks.at(mux) == token;
    }
    void side_clock(int mux, const std::string &token, const std::string &what)
    {
        if (!side_fits(mux, token))
            log_error("slg47910: %s: the BRAM clock output (mux %d) takes %s already\n", what.c_str(), mux,
                      side_clocks.at(mux).c_str());
        side_clocks[mux] = token;
    }

    // A block RAM the synthesiser mapped a memory onto (SLG_BRAM, from
    // flow.sh's brams.txt) is a slice's pins: each port is the pin of its name
    // (BRAM<k>_<port>), driven, held or read as the pin file's would be, and
    // WCLK and RCLK the side's write and read clock outputs, which its four
    // slices share. It takes the slice its SLICE says, or else the first that
    // neither the pin file nor another cell takes, on a side whose clocks it
    // shares.
    void pack_brams(std::vector<std::unique_ptr<CellInfo>> &made,
                    std::vector<std::tuple<Control, NetInfo *, std::string>> &statuses)
    {
        std::vector<CellInfo *> brams;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_BRAM)
                brams.push_back(ci.get());
        for (CellInfo *ci : brams) {
            std::string what = ci->name.str(ctx);
            std::string wclk = clock_token(ci->getPort(id_WCLK), what + " WCLK");
            std::string rclk = clock_token(ci->getPort(id_RCLK), what + " RCLK");
            int want = ci->params.count(id_SLICE) ? int(ci->params.at(id_SLICE).as_int64()) : -1;
            int slice = -1;
            for (int k = 0; k < 8 && slice < 0; k++)
                if ((want < 0 || k == want) && !bram_slices.count(k) && side_fits(k < 4 ? 4 : 6, wclk) &&
                    side_fits(k < 4 ? 5 : 7, rclk))
                    slice = k;
            if (slice < 0)
                log_error("slg47910: no BRAM slice is left for %s: eight slices, the four of a side on one write "
                          "clock and one read clock\n",
                          what.c_str());
            log_info("slg47910: %s is BRAM slice %d\n", what.c_str(), slice);
            bram_slices.insert(slice);
            bram_blocks.insert(slice < 4 ? 'N' : 'S');
            side_clock(slice < 4 ? 4 : 6, wclk, what);
            side_clock(slice < 4 ? 5 : 7, rclk, what);
            std::vector<IdString> pins;
            for (auto &[pin, info] : ci->ports)
                pins.push_back(pin);
            for (IdString pin : pins) {
                NetInfo *net = ci->getPort(pin);
                ci->disconnectPort(pin);
                if (net == nullptr || pin == id_WCLK || pin == id_RCLK)
                    continue;
                std::string name = "BRAM" + std::to_string(slice) + "_" + pin.str(ctx);
                if (status_names().count(name))
                    statuses.push_back({status_names().at(name), net, what});
                else if (control_names().count(name))
                    drive_control(control_names().at(name), net, what, made);
                else
                    log_error("slg47910: %s: a BRAM has no pin %s\n", what.c_str(), pin.c_str(ctx));
            }
            ctx->cells.erase(ci->name);
        }
    }

    // A BRAM pin is timed as the vendor's placer times it, by its ram_def
    // (the largest of each port's pins): what the fabric drives into a write
    // port's pins (nWEN, nWCLKEN, WADDR, WDATA) is set up 1.9 ns before the
    // write clock's edge, into a read port's (nREN, nRCLKEN, RADDR) 1.6 ns
    // before the read clock's, and RDATA leaves 22.6 ns after the read
    // clock's edge (the datasheet's 45 MHz). The pad's cell takes the side's
    // clock net on a port of its own (WCLK, RCLK) that no route reaches: the
    // clock leaves by the side's clock mux, held. The edge is the falling one
    // with WCLKINV or RCLKINV held at 1. RATIO, PD and the CLKINVs are held,
    // not timed; a narrow ratio's address extension rides on WDATA, and is
    // timed as WDATA.
    struct BramArc
    {
        IdString clock;
        ClockEdge edge;
        delay_t delay;
        bool out;
    };
    std::vector<std::tuple<IdString, IdString, Control, bool>> bram_ports; // pad cell, port, pin, RDATA
    dict<std::pair<IdString, IdString>, BramArc> bram_arcs;

    void time_brams()
    {
        static const std::map<std::tuple<int, int, int, bool>, std::string> pins = [] {
            std::map<std::tuple<int, int, int, bool>, std::string> m;
            for (auto &[name, c] : bram_pins())
                if (!m.insert({{c.row, c.col, c.out, name.find("RDATA") != std::string::npos}, name}).second)
                    log_error("slg47910: two BRAM pins at RBB_%d_%d %d\n", c.row, c.col, c.out);
            return m;
        }();
        auto clock_net = [&](int mux) -> NetInfo * {
            if (side_clocks.count(mux)) {
                const std::string &tok = side_clocks.at(mux);
                for (auto &[net, token] : extra_clock_nets)
                    if (token == tok)
                        return const_cast<NetInfo *>(net);
                for (auto &[port, token] : clock_ports)
                    if (token == tok && ctx->ports.count(ctx->id(port)))
                        return ctx->ports.at(ctx->id(port)).net;
            }
            return nullptr;
        };
        auto held_at_1 = [&](const std::string &name) {
            const Control &c = control_names().at(name);
            for (auto &h : held_controls)
                if (h.x == c.col && h.y == c.row && h.out == c.out)
                    return h.value == 1;
            return false;
        };
        for (auto &[cell, port, c, status] : bram_ports) {
            const std::string &name = pins.at({c.row, c.col, c.out, status});
            std::string pin = name.substr(name.find('_') + 1), slice = name.substr(0, name.find('_'));
            bool write = pin == "NWEN" || pin == "NWCLKEN" || pin.rfind("WADDR", 0) == 0 || pin.rfind("WDATA", 0) == 0;
            bool read = pin == "NREN" || pin == "NRCLKEN" || pin.rfind("RADDR", 0) == 0 || status;
            if (!write && !read)
                continue;
            NetInfo *net = clock_net((slice[4] < '4' ? 4 : 6) + read);
            if (net == nullptr)
                continue;
            CellInfo *ci = ctx->cells.at(cell).get();
            IdString cport = read ? id_RCLK : id_WCLK;
            if (!ci->ports.count(cport)) {
                ci->addInput(cport);
                ci->connectPort(cport, net);
                ci->cell_bel_pins[cport] = {};
            }
            bool falling = held_at_1(slice + (read ? "_RCLKINV" : "_WCLKINV"));
            bram_arcs[{cell, port}] = {cport, falling ? FALLING_EDGE : RISING_EDGE,
                                       ctx->getDelayFromNS(status ? 22.6 : write ? 1.9 : 1.6), status};
        }
    }

    void pack_io()
    {
        std::vector<IdString> gone;
        // An inout's buffer splits its net: what drives the port is on the
        // buffer's I, the port's readers on its O (the port's net).
        std::map<NetInfo *, NetInfo *> driven_by;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type.in(ctx->id("$nextpnr_ibuf"), ctx->id("$nextpnr_obuf"), ctx->id("$nextpnr_iobuf"))) {
                if (ci->type == ctx->id("$nextpnr_iobuf") && ci->getPort(id_O) && ci->getPort(id_I))
                    driven_by[ci->getPort(id_O)] = ci->getPort(id_I);
                ci->disconnectPort(id_I);
                ci->disconnectPort(id_O);
                gone.push_back(name);
            }
        for (auto &name : gone)
            ctx->cells.erase(name);

        std::vector<std::unique_ptr<CellInfo>> made;
        std::set<std::string> used;
        std::vector<std::tuple<Control, NetInfo *, std::string>> statuses;
        for (auto &[name, port] : ctx->ports) {
            std::string pname = name.str(ctx);
            if (!port.net)
                continue;
            if (status_ports.count(pname)) {
                if (port.type != PORT_IN)
                    log_error("slg47910: %s reads what the chip states: it must be an input\n", pname.c_str());
                statuses.push_back({status_ports.at(pname), port.net, pname});
                used.insert(pname);
                continue;
            }
            if (!clock_ports.count(pname) && std::any_of(bram_clock_ports.begin(), bram_clock_ports.end(),
                                                         [&](auto &b) { return b.first == pname; })) {
                if (port.type != PORT_OUT)
                    log_error("slg47910: %s carries a BRAM clock: it must be an output\n", pname.c_str());
                used.insert(pname);
                continue;
            }
            if (control_ports.count(pname)) {
                if (port.type != PORT_OUT)
                    log_error("slg47910: %s drives a chip control: it must be an output\n", pname.c_str());
                drive_control(control_ports.at(pname), port.net, pname, made);
                used.insert(pname);
                continue;
            }
            if (clock_ports.count(pname)) {
                if (port.type != PORT_IN)
                    log_error("slg47910: the clock port %s must be an input\n", pname.c_str());
                const std::string &token = clock_ports.at(pname);
                auto cell = std::make_unique<CellInfo>(ctx, ctx->idf("$clk_%s", pname.c_str()), id_SLG_CLKIN);
                cell->addOutput(id_PAD);
                cell->connectPort(id_PAD, port.net);
                BelId bel = ctx->getBelByLocation(Loc(0, 0, CLKIN_Z + clock_tokens().at(token).z));
                cell->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(bel));
                cell->params[id_CLK_TOKEN] = Property(token);
                cell->params[id_CLK_SIDE] = Property(std::string(clock_tokens().at(token).side));
                cell->params[id_CLK_DOMAIN] = Property(clock_domain(token));
                used.insert(pname);
                made.push_back(std::move(cell));
                continue;
            }
            auto cell = std::make_unique<CellInfo>(ctx, ctx->idf("$io_%s", pname.c_str()), id_SLG_IOB);
            if (io_bels.count(pname)) {
                cell->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(io_bels.at(pname)));
                used.insert(pname);
            }
            // What a pad reads is its first input, IN0 (the vendor's Input=0,
            // by O4). A pad the design both drives and reads is driven by a
            // tristate buffer (flow.sh keeps one that drives a port: tribuf
            // -logic): its data goes to PAD, its enable to OE, and the port's
            // net, which the readers are on, to IN0.
            if (port.type != PORT_OUT) {
                CellInfo *tb = driven_by.count(port.net) ? driven_by.at(port.net)->driver.cell : nullptr;
                if (port.type == PORT_INOUT) {
                    if (tb == nullptr || tb->type != ctx->id("$_TBUF_"))
                        log_error("slg47910: the inout %s is not driven by a tristate buffer\n", pname.c_str());
                    NetInfo *data = tb->getPort(ctx->id("A")), *en = tb->getPort(ctx->id("E"));
                    for (const char *pin : {"A", "E", "Y"})
                        tb->disconnectPort(ctx->id(pin));
                    ctx->cells.erase(tb->name);
                    const CellInfo *edrv = en ? en->driver.cell : nullptr;
                    bool off = en == nullptr || (edrv && edrv->type == ctx->id("GND"));
                    if (!off) {
                        cell->addInput(id_PAD);
                        cell->connectPort(id_PAD, data);
                    }
                    if (!off && !(edrv && edrv->type == ctx->id("VCC"))) {
                        cell->addInput(id_OE);
                        cell->connectPort(id_OE, en);
                    }
                }
                cell->addOutput(id_IN0);
                cell->connectPort(id_IN0, port.net);
                made.push_back(std::move(cell));
                continue;
            }
            NetInfo *out_data = port.net;
            CellInfo *tb = out_data ? out_data->driver.cell : nullptr;
            if (tb != nullptr && tb->type == ctx->id("$_TBUF_")) {
                NetInfo *data = tb->getPort(ctx->id("A")), *en = tb->getPort(ctx->id("E"));
                for (const char *pin : {"A", "E", "Y"})
                    tb->disconnectPort(ctx->id(pin));
                ctx->cells.erase(tb->name);
                const CellInfo *edrv = en ? en->driver.cell : nullptr;
                bool off = en == nullptr || (edrv && edrv->type == ctx->id("GND"));
                if (off)
                    continue;
                if (!(edrv && edrv->type == ctx->id("VCC"))) {
                    cell->addInput(id_OE);
                    cell->connectPort(id_OE, en);
                }
                out_data = data;
            }
            cell->addInput(id_PAD);
            // A pad held at a constant has a constant of its own, which the
            // placer can put beside it: the design's one would be wherever its
            // many flip-flops' enables want it.
            const CellInfo *driver = out_data ? out_data->driver.cell : nullptr;
            bool vcc = driver && driver->type == ctx->id("VCC"), gnd = driver && driver->type == ctx->id("GND");
            if (vcc || gnd) {
                auto lut = std::make_unique<CellInfo>(ctx, ctx->idf("$const_%s", pname.c_str()), id_SLG_LUT);
                lut->params[id_INIT] = Property(vcc ? 0xFFFFFFFFFFFFFFFFull : 0ull, 64);
                lut->params[id_LUT_MODE] = Property("LUT5");
                lut->addOutput(id_O);
                NetInfo *held = ctx->createNet(ctx->idf("$const_%s_o", pname.c_str()));
                lut->connectPort(id_O, held);
                cell->connectPort(id_PAD, held);
                made.push_back(std::move(lut));
            } else
                cell->connectPort(id_PAD, out_data);
            made.push_back(std::move(cell));
        }
        // A BRAM clock output takes its port's clock input, or the clock input
        // whose net its port carries.
        for (auto &[pname, mux] : bram_clock_ports) {
            NetInfo *net = ctx->ports.count(ctx->id(pname)) ? ctx->ports.at(ctx->id(pname)).net : nullptr;
            side_clock(mux, clock_ports.count(pname) ? clock_ports.at(pname) : clock_token(net, pname), pname);
        }
        pack_pll(made, statuses);
        pack_brams(made, statuses);
        for (auto &[mux, token] : side_clocks)
            bram_clocks.push_back({mux, token});
        // What the chip states leaves its pad by one of the pad's inputs: an
        // output of the cell that holds the pad (its controls, the oscillator's
        // enable), or of one of its own.
        for (auto &[c, net, pname] : statuses) {
            std::string bel = ctx->nameOfBel(iob_at(c.row, c.col, pname));
            CellInfo *pad = nullptr;
            for (auto &cell : made)
                if (cell->attrs.count(ctx->id("BEL")) && cell->attrs.at(ctx->id("BEL")).as_string() == bel)
                    pad = cell.get();
            if (pad == nullptr) {
                made.push_back(std::make_unique<CellInfo>(ctx, ctx->idf("$st_%d_%d", c.row, c.col), id_SLG_IOB));
                pad = made.back().get();
                pad->attrs[ctx->id("BEL")] = bel;
            }
            IdString pin = c.out ? id_IN1 : id_IN0;
            pad->addOutput(pin);
            pad->connectPort(pin, net);
            if (is_bram_pad(c.row, c.col))
                bram_ports.push_back({pad->name, pin, c, true});
        }
        for (auto &cell : made)
            ctx->cells[cell->name] = std::move(cell);
        time_brams();
        for (auto &[port, bel] : io_bels)
            if (!used.count(port))
                log_error("slg47910: the pin file names a port %s the design has not\n", port.c_str());
        for (auto &[port, c] : control_ports)
            if (!used.count(port))
                log_error("slg47910: the pin file names a port %s the design has not\n", port.c_str());
        for (auto &[port, token] : clock_ports)
            if (!used.count(port))
                log_error("slg47910: the pin file names a clock port %s the design has not\n", port.c_str());
        for (auto &[port, mux] : bram_clock_ports)
            if (!used.count(port))
                log_error("slg47910: the pin file names a port %s the design has not\n", port.c_str());
    }

    static int lut_inputs(IdString type)
    {
        if (type == id_INV || type == id_LUT1)
            return 1;
        if (type == id_LUT2)
            return 2;
        if (type == id_LUT3)
            return 3;
        if (type == id_LUT4)
            return 4;
        if (type == id_LUT5)
            return 5;
        return 6;
    }

    void pack_luts()
    {
        for (auto &[name, ci] : ctx->cells) {
            if (!ci->type.in(id_LUT1, id_LUT2, id_LUT3, id_LUT4, id_LUT5, id_LUT6, id_INV))
                continue;
            int n = lut_inputs(ci->type);
            bool inv = ci->type == id_INV;
            auto init = ci->params.find(id_INIT);
            ci->type = id_SLG_LUT;
            if (inv)
                ci->params[id_INIT] = Property(0x1ull, 64);
            else if (init != ci->params.end())
                ci->params[id_INIT] = Property(uint64_t(init->second.as_int64()), 64);
            // LUT5 mode: the LUT6's mux passes the LUT5 half unchanged when I5 is unused
            bool lut5 = n <= 5;
            if (!lut5 && init != ci->params.end()) {
                uint64_t raw = uint64_t(init->second.as_int64());
                lut5 = (raw >> 32) == (raw & 0xFFFFFFFFull);
            }
            ci->params[id_LUT_MODE] = lut5 ? Property("LUT5") : Property("LUT6");
            if (n == 1 && ci->ports.count(id_I))
                ci->renamePort(id_I, id_I0);
            if (n == 1 && ci->ports.count(id_A))
                ci->renamePort(id_A, id_I0);
        }
    }

    // The fabric's flip-flops have no inverting D: IS_D_INVERTED becomes an inverting LUT.
    void pack_ffs()
    {
        std::vector<std::unique_ptr<CellInfo>> made;
        for (auto &[name, ci] : ctx->cells) {
            if (!ci->type.in(id_FDRE, id_FDSE, id_FDCE, id_FDPE, id_FDRE_1, id_FDSE_1, id_FDCE_1, id_FDPE_1))
                continue;
            if (ci->type.in(id_FDRE_1, id_FDSE_1, id_FDCE_1, id_FDPE_1)) {
                ci->params[id_IS_C_INVERTED] = Property(1);
                if (ci->type == id_FDRE_1)
                    ci->type = id_FDRE;
                else if (ci->type == id_FDSE_1)
                    ci->type = id_FDSE;
                else if (ci->type == id_FDCE_1)
                    ci->type = id_FDCE;
                else if (ci->type == id_FDPE_1)
                    ci->type = id_FDPE;
            }
            auto dinv = ci->params.find(id_IS_D_INVERTED);
            if (dinv != ci->params.end() && dinv->second.as_int64() != 0) {
                NetInfo *d = ci->getPort(id_D);
                auto lut = std::make_unique<CellInfo>(ctx, ctx->idf("%s$dinv", name.c_str(ctx)), id_SLG_LUT);
                lut->params[id_INIT] = Property(0x1ull, 64);
                lut->params[id_LUT_MODE] = Property("LUT5");
                NetInfo *inverted = ctx->createNet(ctx->idf("%s$dinv_o", name.c_str(ctx)));
                lut->addInput(id_I0);
                lut->addOutput(id_O);
                if (d) {
                    ci->disconnectPort(id_D);
                    lut->connectPort(id_I0, d);
                }
                lut->connectPort(id_O, inverted);
                ci->connectPort(id_D, inverted);
                ci->params.erase(id_IS_D_INVERTED);
                made.push_back(std::move(lut));
            }
            ci->params[id_FF_TYPE] = Property(ci->type.str(ctx));
            ci->type = id_SLG_FF;
            if (ci->ports.count(id_C))
                ci->renamePort(id_C, id_CLK);
            // every kind of reset or set is the bel's one R
            for (IdString p : {id_S, id_CLR, id_PRE})
                if (ci->ports.count(p))
                    ci->renamePort(p, id_R);
            // A site selects a constant enable or reset in its own MUX_CE and
            // MUX_SR: it takes no route, and the constant need not reach it.
            for (auto [port, held, other, key] :
                 {std::tuple<IdString, const char *, const char *, const char *>{id_CE, "VCC", "GND", "CE_CONST"},
                  {id_R, "GND", "VCC", "R_CONST"}}) {
                NetInfo *net = ci->getPort(port);
                const CellInfo *driver = net ? net->driver.cell : nullptr;
                if (driver == nullptr)
                    continue;
                if (driver->type == ctx->id(other))
                    log_error("slg47910: %s holds its %s at %s: a flip-flop that never runs or is always "
                              "reset is not supported\n",
                              name.c_str(ctx), port.c_str(ctx), other);
                if (driver->type == ctx->id(held)) {
                    ci->disconnectPort(port);
                    ci->params[ctx->id(key)] = Property(std::string("$PACKER_") + held);
                }
            }
        }
        for (auto &cell : made)
            ctx->cells[cell->name] = std::move(cell);
    }

    // A flip-flop whose clock the fabric makes (a LUT, another flip-flop, a
    // pad that is no clock input) takes it back by the vendor's logic as clock
    // (app notes AN-FG-009, AN-FG-019): the net leaves at pad (31,11)'s first
    // output, the enable of that lane, (31,12)'s first output, held at 1, and
    // comes back as clock input E0, which only domain 1 takes (mux 9: the
    // vendor's builds of a counter on each lane, 2026-11-17; with W0, E0 and
    // E1 its placer stops before placing). One clock a design, then.
    void pack_fabric_clocks()
    {
        std::map<IdString, std::vector<CellInfo *>> clocked;
        for (auto &[name, ci] : ctx->cells) {
            NetInfo *clk = ci->type.in(id_SLG_FF, id_SLG_RAM) ? ci->getPort(id_CLK) : nullptr;
            if (clk != nullptr && clk->driver.cell != nullptr && clk->driver.cell->type != id_SLG_CLKIN)
                clocked[clk->name].push_back(ci.get());
        }
        if (clocked.empty())
            return;
        if (clocked.size() > 1)
            log_error("slg47910: %zu clocks are made in the fabric (%s, %s, ...): the chip takes back one\n",
                      clocked.size(), clocked.begin()->first.c_str(ctx), std::next(clocked.begin())->first.c_str(ctx));
        for (auto &[port, token] : clock_ports)
            if (clock_domain(token) == 1)
                log_error("slg47910: the clock %s made in the fabric needs domain 1, which %s (%s) takes\n",
                          clocked.begin()->first.c_str(ctx), port.c_str(), token.c_str());
        auto &[name, ffs] = *clocked.begin();
        NetInfo *made = ctx->nets.at(name).get();

        auto pad = std::make_unique<CellInfo>(ctx, ctx->id("$lac_31_11"), id_SLG_IOB);
        pad->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(iob_at(31, 11, "logic as clock")));
        pad->attrs[ctx->id("CONTROL")] = Property(1);
        pad->addInput(id_PAD);
        pad->connectPort(id_PAD, made);
        held_controls.push_back({12, 31, 0, 1});

        auto clkin = std::make_unique<CellInfo>(ctx, ctx->id("$clk_$lac"), id_SLG_CLKIN);
        const ClockToken &e0 = clock_tokens().at("E0");
        clkin->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(ctx->getBelByLocation(Loc(0, 0, CLKIN_Z + e0.z))));
        clkin->params[id_CLK_TOKEN] = Property(std::string("E0"));
        clkin->params[id_CLK_SIDE] = Property(std::string(e0.side));
        clkin->params[id_CLK_DOMAIN] = Property(e0.domain);
        NetInfo *back = ctx->createNet(ctx->id("$lac_clk"));
        clkin->addOutput(id_PAD);
        clkin->connectPort(id_PAD, back);
        for (CellInfo *ff : ffs) {
            ff->disconnectPort(id_CLK);
            ff->connectPort(id_CLK, back);
        }
        log_info("slg47910: %zu flip-flops on %s, a clock made in the fabric: out at pad (31,11), back on E0\n",
                 ffs.size(), name.c_str(ctx));
        ctx->cells[pad->name] = std::move(pad);
        ctx->cells[clkin->name] = std::move(clkin);
    }

    // Falling-edge flip-flops (IS_C_INVERTED=1) and distributed RAMs/SRLs
    // (IS_WCLK_INVERTED=1 / IS_CLK_INVERTED=1) use domain 1's global clock
    // inverter (CLK_9_INV=1). Domain 1 can share the same clock source token
    // as domain 0 (W0, W1, or N0) via the CLKIN_INV bel.
    // The clock net domain 1 inverts (CLK_9_INV) for one of domain 0's
    // clocks, and the clock it inverts.
    dict<IdString, NetInfo *> inverted_clocks;
    IdString id_clk_timed; // a cell's port of no bel pin, on the clock it inverts

    // A cell clocked by an inverted clock is timed on the falling edge of
    // the clock it inverts, so a path between the two is given half a
    // period, as it has, and not taken for one between unrelated clocks.
    // The cell takes that clock on a port of its own, as an IOB's flip-flop
    // does; its CLK stays on the inverted net, which is the one routed.
    void time_inverted_clocks()
    {
        id_clk_timed = ctx->id("CLK_TIMED");
        int n = 0;
        for (auto &[name, ci] : ctx->cells) {
            NetInfo *clk = ci->getPort(id_CLK);
            if (clk == nullptr || !inverted_clocks.count(clk->name))
                continue;
            ci->addInput(id_clk_timed);
            ci->connectPort(id_clk_timed, inverted_clocks.at(clk->name));
            ci->cell_bel_pins[id_clk_timed] = {};
            n++;
        }
        for (auto &[inv, orig] : inverted_clocks)
            log_info("slg47910: %d cell(s) on %s timed on the falling edge of %s\n", n, inv.c_str(ctx),
                     orig->name.c_str(ctx));
    }

    void pack_inverted_clocks()
    {
        auto is_inv = [&](const CellInfo *ci) {
            if (ci->type == id_SLG_FF)
                return param(ci, id_IS_C_INVERTED) != 0;
            if (ci->type == id_SLG_RAM)
                return param(ci, id_IS_WCLK_INVERTED) != 0 || param(ci, id_IS_CLK_INVERTED) != 0;
            return false;
        };
        std::map<NetInfo *, std::vector<CellInfo *>> inv_by_net;
        for (auto &[name, ci] : ctx->cells) {
            if (!ci->type.in(id_SLG_FF, id_SLG_RAM) || !is_inv(ci.get()))
                continue;
            NetInfo *clk = ci->getPort(id_CLK);
            if (clk == nullptr)
                log_error("slg47910: %s has inverted clock but no CLK connected\n", name.c_str(ctx));
            inv_by_net[clk].push_back(ci.get());
        }
        if (inv_by_net.empty())
            return;
        if (inv_by_net.size() > 1)
            log_error("slg47910: falling-edge clock used on %zu different clocks: SLG47910 has only one inverted clock "
                      "domain (CLK_9_INV)\n",
                      inv_by_net.size());

        NetInfo *orig_clk = inv_by_net.begin()->first;
        std::vector<CellInfo *> &inv_cells = inv_by_net.begin()->second;
        CellInfo *orig_clkin = orig_clk->driver.cell;
        if (orig_clkin == nullptr || orig_clkin->type != id_SLG_CLKIN)
            log_error("slg47910: inverted clock net %s has no SLG_CLKIN driver\n", orig_clk->name.c_str(ctx));

        int orig_dom = int(param(orig_clkin, id_CLK_DOMAIN));
        std::string token = text(orig_clkin, id_CLK_TOKEN);
        std::string side = text(orig_clkin, id_CLK_SIDE);

        if (orig_dom == 1) {
            // Check whether any non-inverted cell uses this same domain-1 clock.
            for (auto &[name, ci] : ctx->cells)
                if (ci->type.in(id_SLG_FF, id_SLG_RAM) && ci->getPort(id_CLK) == orig_clk && !is_inv(ci.get()))
                    log_error("slg47910: clock %s (%s) is on domain 1 and cannot serve both posedge and negedge "
                              "flip-flops (only CLK_9 has an inverter)\n",
                              orig_clk->name.c_str(ctx), token.c_str());
            orig_clkin->params[id_CLK_INV] = Property(1);
            for (CellInfo *ci : inv_cells) {
                ci->params.erase(id_IS_C_INVERTED);
                ci->params.erase(id_IS_WCLK_INVERTED);
                ci->params.erase(id_IS_CLK_INVERTED);
            }
            log_info("slg47910: inverted domain 1 clock %s (%s, CLK_9_INV=1) for %zu cell(s)\n",
                     orig_clk->name.c_str(ctx), token.c_str(), inv_cells.size());
            return;
        }

        // orig_dom == 0: allocate domain 1 (CLK_9_INV=1) with the same source token.
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_CLKIN && int(param(ci.get(), id_CLK_DOMAIN)) == 1)
                log_error("slg47910: falling-edge clock on %s (%s) needs domain 1 (CLK_9_INV), which %s already takes\n",
                          orig_clk->name.c_str(ctx), token.c_str(), name.c_str(ctx));

        auto clkin = std::make_unique<CellInfo>(ctx, ctx->id("$clk_$inv"), id_SLG_CLKIN);
        clkin->attrs[ctx->id("BEL")] = std::string(ctx->nameOfBel(ctx->getBelByLocation(Loc(0, 0, CLKIN_Z + 6))));
        clkin->params[id_CLK_TOKEN] = Property(token);
        clkin->params[id_CLK_SIDE] = Property(side);
        clkin->params[id_CLK_DOMAIN] = Property(1);
        clkin->params[id_CLK_INV] = Property(1);
        NetInfo *inv_net = ctx->createNet(ctx->idf("$clk_inv_%s", orig_clk->name.c_str(ctx)));
        inverted_clocks[inv_net->name] = orig_clk;
        clkin->addOutput(id_PAD);
        clkin->connectPort(id_PAD, inv_net);
        for (CellInfo *ci : inv_cells) {
            ci->disconnectPort(id_CLK);
            ci->connectPort(id_CLK, inv_net);
            ci->params.erase(id_IS_C_INVERTED);
            ci->params.erase(id_IS_WCLK_INVERTED);
            ci->params.erase(id_IS_CLK_INVERTED);
        }
        log_info("slg47910: %zu falling-edge cell(s) on %s (%s) mapped to domain 1 (CLK_9_INV=1)\n", inv_cells.size(),
                 orig_clk->name.c_str(ctx), token.c_str());
        ctx->cells[clkin->name] = std::move(clkin);
    }

    // A pad's flip-flop is timed as the fabric's (timing.json's FF): the
    // vendor's flow never uses it, so its data states no arcs of its own,
    // and the clock reaches the edge's blocks when it reaches the others
    // (combined_clk.csv). The pad takes its clock on a CLK port of no bel
    // pin, as the BRAM's ports do: the clock is not routed there.
    void clock_iob_ff(CellInfo *ci, NetInfo *clk_net)
    {
        ci->addInput(id_CLK);
        ci->connectPort(id_CLK, clk_net);
        ci->cell_bel_pins[id_CLK] = {};
    }
    bool iob_ff_port(const CellInfo *cell, IdString port) const
    {
        return cell->type == id_SLG_IOB && ((port == id_PAD && iob_out_ff_clk.count(cell->name)) ||
                                            (port == id_IN0 && iob_in_ff_clk.count(cell->name)));
    }

    // Pack plain FDRE (INIT=0, no CE, no R) directly feeding a pure-output
    // GPIO pad or fed directly by a pure-input GPIO pad into the pad's
    // dedicated IOB flip-flop (unless opted out with (* IOB = "FALSE" *)).
    void pack_iob_ffs()
    {
        auto opt_out_attrs = [&](const dict<IdString, Property> &attrs) {
            auto it = attrs.find(id_IOB);
            if (it == attrs.end())
                return false;
            std::string v = it->second.as_string();
            for (auto &c : v)
                c = tolower(c);
            return v == "false" || v == "0" || v == "no";
        };
        auto opt_out = [&](const CellInfo *ci) { return opt_out_attrs(ci->attrs); };
        auto plain_ff = [&](const CellInfo *ff) {
            return ff != nullptr && ff->type == id_SLG_FF && ff->cluster == ClusterId() &&
                   text(ff, id_FF_TYPE) == "FDRE" && param(ff, id_INIT) == 0 && ff->getPort(id_CE) == nullptr &&
                   ff->getPort(id_R) == nullptr && ff->getPort(id_CLK) != nullptr && !opt_out(ff);
        };
        auto is_gpio_pad = [&](const CellInfo *iob) {
            if (iob->type != id_SLG_IOB || iob->attrs.count(ctx->id("CONTROL")) || opt_out(iob))
                return false;
            auto it = iob->attrs.find(ctx->id("BEL"));
            if (it == iob->attrs.end())
                return false;
            BelId bel = ctx->getBelByNameStr(it->second.as_string());
            if (bel == BelId())
                return false;
            Loc loc = ctx->getBelLocation(bel);
            return gpio_index(loc.y, loc.x) >= 0;
        };

        std::vector<IdString> erase_ffs;
        int n_out = 0, n_in = 0;

        // First pass: output IOB FFs
        for (auto &[name, ci] : ctx->cells) {
            if (!is_gpio_pad(ci.get()))
                continue;
            if (!ci->ports.count(id_PAD) || ci->ports.count(id_OE) || ci->ports.count(id_IN0))
                continue;
            NetInfo *pad_net = ci->getPort(id_PAD);
            if (pad_net == nullptr || pad_net->users.entries() != 1 || opt_out_attrs(pad_net->attrs))
                continue;
            CellInfo *ff = pad_net->driver.cell;
            if (!plain_ff(ff) || pad_net->driver.port != id_Q)
                continue;
            NetInfo *d_net = ff->getPort(id_D);
            NetInfo *clk_net = ff->getPort(id_CLK);
            if (d_net == nullptr)
                continue;
            ci->disconnectPort(id_PAD);
            ff->disconnectPort(id_D);
            ff->disconnectPort(id_Q);
            ff->disconnectPort(id_CLK);
            ci->connectPort(id_PAD, d_net);
            ci->params[id_OUT_FF] = Property(1);
            iob_out_ff_clk[ci->name] = clk_net;
            clock_iob_ff(ci.get(), clk_net);
            erase_ffs.push_back(ff->name);
            n_out++;
        }
        for (IdString fn : erase_ffs)
            ctx->cells.erase(fn);
        erase_ffs.clear();

        // Second pass: input IOB FFs
        for (auto &[name, ci] : ctx->cells) {
            if (!is_gpio_pad(ci.get()))
                continue;
            if (!ci->ports.count(id_IN0) || ci->ports.count(id_PAD) || ci->ports.count(id_OE))
                continue;
            NetInfo *in_net = ci->getPort(id_IN0);
            if (in_net == nullptr || in_net->users.entries() != 1 || opt_out_attrs(in_net->attrs))
                continue;
            const PortRef &usr = *in_net->users.begin();
            CellInfo *ff = usr.cell;
            if (usr.port != id_D || !plain_ff(ff))
                continue;
            NetInfo *q_net = ff->getPort(id_Q);
            NetInfo *clk_net = ff->getPort(id_CLK);
            if (q_net == nullptr || opt_out_attrs(q_net->attrs))
                continue;
            ci->disconnectPort(id_IN0);
            ff->disconnectPort(id_D);
            ff->disconnectPort(id_Q);
            ff->disconnectPort(id_CLK);
            ci->connectPort(id_IN0, q_net);
            ci->params[id_IN_FF] = Property(1);
            iob_in_ff_clk[ci->name] = clk_net;
            clock_iob_ff(ci.get(), clk_net);
            erase_ffs.push_back(ff->name);
            n_in++;
        }
        for (IdString fn : erase_ffs)
            ctx->cells.erase(fn);

        if (n_out || n_in)
            log_info("slg47910: packed %d output and %d input IOB flip-flop(s)\n", n_out, n_in);
    }

    // A flip-flop driven by a LUT goes in its LUT's cluster and takes D by the
    // dedicated path. One whose D is any other net (another flip-flop, a net a
    // clustered LUT drives) takes it from the fabric (XI); a constant D, which
    // is not routed, gets a LUT of its own that holds it.
    void pair_ffs()
    {
        std::vector<std::unique_ptr<CellInfo>> made;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_FF)
                continue;
            NetInfo *d = ci->getPort(id_D);
            if (d == nullptr)
                continue;
            CellInfo *lut = d->driver.cell;
            bool constant = lut != nullptr && lut->type.in(ctx->id("VCC"), ctx->id("GND"));
            if (!constant && (lut == nullptr || lut->type != id_SLG_LUT || d->driver.port != id_O ||
                              lut->cluster != ClusterId()))
                continue;
            if (constant) {
                auto buf = std::make_unique<CellInfo>(ctx, ctx->idf("%s$buf", name.c_str(ctx)), id_SLG_LUT);
                buf->params[id_INIT] = Property(0x2ull, 64);
                buf->params[id_LUT_MODE] = Property("LUT5");
                NetInfo *out = ctx->createNet(ctx->idf("%s$buf_o", name.c_str(ctx)));
                buf->addInput(id_I0);
                buf->addOutput(id_O);
                ci->disconnectPort(id_D);
                buf->connectPort(id_I0, d);
                buf->connectPort(id_O, out);
                ci->connectPort(id_D, out);
                lut = buf.get();
                made.push_back(std::move(buf));
            }
            lut->cluster = lut->name;
            lut->constr_abs_z = false;
            lut->constr_z = 0;
            ci->cluster = lut->name;
            ci->constr_abs_z = false;
            ci->constr_z = FF_Z;
            lut->constr_children.push_back(ci.get());
        }
        for (auto &cell : made)
            ctx->cells[cell->name] = std::move(cell);
        log_info("slg47910: %zu flip-flops hold a constant D in a LUT of their own\n", made.size());
    }

    // A CARRY4 chain (each one's CO[3] the next one's CI) becomes a bit of the
    // fabric's chain per slice, SLG_CARRY: P from the LUT that drives S, in its
    // slice; G on DI (XI, or a constant MUX_xI holds); the carry in from the bit
    // below, or a constant (CIN_SEL) at the chain's foot; O the sum. A chain is
    // one cluster rooted at its first bit, with the bits' LUTs and the
    // flip-flops that take a sum and nothing else, up one column of sites
    // (getClusterPlacement).
    void pack_carry()
    {
        auto bus = [&](CellInfo *ci, const char *port, int i) { return ci->getPort(ctx->idf("%s[%d]", port, i)); };
        // 0 or 1 for a constant (no net is 0), -1 for a signal
        auto constant = [&](const NetInfo *net) {
            const CellInfo *d = net ? net->driver.cell : nullptr;
            return net == nullptr || (d && d->type == ctx->id("GND")) ? 0 : d && d->type == ctx->id("VCC") ? 1 : -1;
        };
        std::vector<CellInfo *> carry4s;
        std::map<CellInfo *, CellInfo *> next;
        std::set<CellInfo *> continued;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_CARRY4)
                carry4s.push_back(ci.get());
        for (CellInfo *c : carry4s) {
            const NetInfo *ci = c->getPort(id_CI);
            if (ci && ci->driver.cell && ci->driver.cell->type == id_CARRY4 && ci->driver.port == ctx->id("CO[3]")) {
                next[ci->driver.cell] = c;
                continued.insert(c);
            }
        }
        struct Bit
        {
            NetInfo *s, *di, *o, *co;
        };
        int chains = 0;
        for (CellInfo *head : carry4s) {
            if (continued.count(head))
                continue;
            // The carry in: CI | CYINIT of the first.
            NetInfo *ci = head->getPort(id_CI), *cyinit = head->getPort(id_CYINIT);
            int ci_const = constant(ci), cyinit_const = constant(cyinit);
            NetInfo *carry_in = nullptr;
            if (ci_const == 1 || cyinit_const == 1)
                ci_const = 1;
            else if (ci_const == -1 && cyinit_const == -1)
                log_error("slg47910: %s takes a carry in on CI and on CYINIT\n", head->name.c_str(ctx));
            else if (ci_const == -1 || cyinit_const == -1)
                carry_in = ci_const == -1 ? ci : cyinit, ci_const = 0;
            std::vector<Bit> bits;
            // A carry in from logic enters as the generate of a bit that propagates nothing.
            if (carry_in)
                bits.push_back({nullptr, carry_in, nullptr, nullptr});
            for (CellInfo *c = head; c; c = next.count(c) ? next.at(c) : nullptr) {
                for (int i = 0; i < 4; i++)
                    bits.push_back({bus(c, "S", i), bus(c, "DI", i), bus(c, "O", i), bus(c, "CO", i)});
                for (auto port : std::vector<IdString>{id_CI, id_CYINIT})
                    c->disconnectPort(port);
                for (int i = 0; i < 4; i++)
                    for (const char *port : {"S", "DI", "O", "CO"})
                        c->disconnectPort(ctx->idf("%s[%d]", port, i));
            }
            // Bits past the last that anything takes are not built.
            auto used = [](const NetInfo *net) { return net != nullptr && net->users.entries() > 0; };
            while (!bits.empty() && !used(bits.back().o) && !used(bits.back().co))
                bits.pop_back();
            if (bits.empty())
                continue;
            // A bit leaves its site by one pin (its slice's xMUX): if both a
            // bit's sum (O) and carry-out (CO) have fabric users, split the
            // chain there so a P=0 bit outputs CO cleanly and the rest restarts
            // with carry_in = CO.
            struct SubChain
            {
                std::vector<Bit> bits;
                int ci_const;
            };
            std::vector<SubChain> subchains;
            {
                std::vector<Bit> cur;
                int cur_ci = ci_const;
                for (size_t i = 0; i < bits.size(); i++) {
                    cur.push_back(bits[i]);
                    if (i + 1 < bits.size() && used(bits[i].o) && used(bits[i].co)) {
                        NetInfo *split_co = bits[i].co;
                        cur.back().co = nullptr;
                        cur.push_back({nullptr, nullptr, split_co, nullptr});
                        subchains.push_back({std::move(cur), cur_ci});
                        cur.clear();
                        cur.push_back({nullptr, split_co, nullptr, nullptr});
                        cur_ci = 0;
                    }
                }
                if (!cur.empty()) {
                    if (used(cur.back().o) && used(cur.back().co)) {
                        cur.push_back({nullptr, nullptr, cur.back().co, nullptr});
                        cur[cur.size() - 2].co = nullptr;
                    }
                    subchains.push_back({std::move(cur), cur_ci});
                }
            }
            for (auto &sc : subchains) {
            std::vector<Bit> &sbits = sc.bits;
            int sci_const = sc.ci_const;
            if (sbits.size() > 40)
                log_error("slg47910: the carry chain from %s is %zu bits long: a column holds 40\n",
                          head->name.c_str(ctx), sbits.size());
            chains++;
            CellInfo *root = nullptr;
            NetInfo *below = nullptr;
            std::vector<CellInfo *> luts, ffs;
            std::vector<const NetInfo *> gs;
            auto join = [&](CellInfo *cell, int k, int z) {
                cell->cluster = root->name;
                cell->constr_abs_z = true;
                cell->constr_z = z;
                cell->constr_x = 0;
                cell->constr_y = k / 4; // the site up the column (getClusterPlacement)
                if (cell != root)
                    root->constr_children.push_back(cell);
            };
            for (int k = 0; k < int(sbits.size()); k++) {
                Bit &b = sbits[k];
                CellInfo *bit = ctx->createCell(ctx->idf("%s$c%d$bit%d", head->name.c_str(ctx), chains, k), id_SLG_CARRY);
                for (IdString port : {id_P, id_DI, id_CI})
                    bit->addInput(port);
                bit->addOutput(id_O);
                bit->addOutput(id_CO);
                if (root == nullptr)
                    root = bit;
                join(bit, k, CARRY_Z + k % 4);
                if (k == 0)
                    bit->params[id_CI_CONST] = Property(sci_const);
                else
                    bit->connectPort(id_CI, below);
                below = b.co ? b.co : k + 1 < int(sbits.size()) ? ctx->createNet(ctx->idf("%s$co", bit->name.c_str(ctx))) : nullptr;
                if (below)
                    bit->connectPort(id_CO, below);
                if (b.o)
                    bit->connectPort(id_O, b.o);
                if (constant(b.di) >= 0)
                    bit->params[id_DI_CONST] = Property(constant(b.di));
                else
                    bit->connectPort(id_DI, b.di);
                // P: the LUT that drives S, or one that holds S (a buffer, a
                // constant). Not one that takes I5: with four routed G a block
                // has no I5 pin to spare for it.
                CellInfo *lut = b.s ? b.s->driver.cell : nullptr;
                if (lut && lut->type == id_SLG_LUT && b.s->driver.port == id_O && lut->cluster == ClusterId() &&
                    lut->getPort(id_I5) == nullptr)
                    bit->connectPort(id_P, b.s);
                else {
                    lut = ctx->createCell(ctx->idf("%s$p", bit->name.c_str(ctx)), id_SLG_LUT);
                    int held = constant(b.s);
                    lut->params[id_INIT] = Property(held == 1 ? 0xFFFFFFFFFFFFFFFFull : held == 0 ? 0ull : 0x2ull, 64);
                    lut->params[id_LUT_MODE] = Property("LUT5");
                    lut->addOutput(id_O);
                    if (held < 0) {
                        lut->addInput(id_I0);
                        lut->connectPort(id_I0, b.s);
                    }
                    NetInfo *p = ctx->createNet(ctx->idf("%s$p", bit->name.c_str(ctx)));
                    lut->connectPort(id_O, p);
                    bit->connectPort(id_P, p);
                }
                join(lut, k, k % 4);
                luts.push_back(lut);
                ffs.push_back(nullptr);
                // a flip-flop that takes the sum and is all the sum drives
                if (b.o && b.o->users.entries() == 1) {
                    const PortRef &usr = *b.o->users.begin();
                    if (usr.cell->type == id_SLG_FF && usr.port == id_D && usr.cell->cluster == ClusterId())
                        ffs.back() = usr.cell;
                }
                gs.push_back(bit->getPort(id_DI));
            }
            // A site's four I5 pins bring in its bits' G, its LUTs' I5 and its
            // flip-flops' enable and reset, and its flip-flops share one enable
            // and one set/reset: a site whose flip-flops would want more leaves
            // them out, to take the sum by xMUX where they are.
            for (int k0 = 0; k0 < int(sbits.size()); k0 += 4) {
                std::set<const NetInfo *> nets;
                for (int k = k0; k < std::min(k0 + 4, int(sbits.size())); k++) {
                    nets.insert(gs[k]);
                    nets.insert(luts[k]->getPort(id_I5));
                }
                std::set<const NetInfo *> with_ffs = nets;
                // and one enable, one set/reset, acting at once or on the clock
                std::set<std::tuple<const NetInfo *, const NetInfo *, bool>> controls;
                for (int k = k0; k < std::min(k0 + 4, int(sbits.size())); k++)
                    if (ffs[k]) {
                        with_ffs.insert(ffs[k]->getPort(id_CE)), with_ffs.insert(ffs[k]->getPort(id_R));
                        controls.insert({ffs[k]->getPort(id_CE), ffs[k]->getPort(id_R),
                                         ff_type_is(ffs[k], "FDCE", "FDPE")});
                    }
                with_ffs.erase(nullptr);
                if (with_ffs.size() > 4 || controls.size() > 1)
                    continue;
                for (int k = k0; k < std::min(k0 + 4, int(sbits.size())); k++)
                    if (ffs[k])
                        join(ffs[k], k, FF_Z + k % 4);
            }
            }
        }
        for (CellInfo *c : carry4s)
            ctx->cells.erase(c->name);
        if (chains)
            log_info("slg47910: %d carry chains\n", chains);
    }

    // A MUXF8 with the two MUXF7 it takes, or a MUXF7 alone, is one cluster
    // with the LUTs they take: the site's F7A (A or B, selected by A's XI),
    // F7C (C or D, by C's XI) and F8 (F7A or F7C, by B's XI) take only their
    // own slices' LUTs (gen). An input no LUT of its own drives (a LUT taken
    // by another cluster, a constant) gets a LUT that passes it on.
    void pack_muxf()
    {
        int muxes = 0;
        auto lut_for = [&](CellInfo *mux, IdString port) {
            NetInfo *net = mux->getPort(port);
            CellInfo *lut = net ? net->driver.cell : nullptr;
            if (lut && lut->type == id_SLG_LUT && net->driver.port == id_O && lut->cluster == ClusterId())
                return lut;
            lut = ctx->createCell(ctx->idf("%s$%s", mux->name.c_str(ctx), port.c_str(ctx)), id_SLG_LUT);
            lut->params[id_INIT] = Property(net ? 0x2ull : 0ull, 64);
            lut->params[id_LUT_MODE] = Property("LUT5");
            lut->addOutput(id_O);
            NetInfo *passed = ctx->createNet(ctx->idf("%s$%s", mux->name.c_str(ctx), port.c_str(ctx)));
            if (net) {
                lut->addInput(id_I0);
                mux->disconnectPort(port);
                lut->connectPort(id_I0, net);
            }
            lut->connectPort(id_O, passed);
            mux->connectPort(port, passed);
            return lut;
        };
        auto join = [&](CellInfo *root, CellInfo *cell, int z) {
            cell->cluster = root->name;
            cell->constr_abs_z = true;
            cell->constr_z = z;
            if (cell != root)
                root->constr_children.push_back(cell);
        };
        std::vector<CellInfo *> f7s, f8s;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type.in(id_MUXF7, id_MUXF8)) {
                const NetInfo *sel = ci->getPort(id_S);
                if (sel == nullptr || sel->driver.cell == nullptr ||
                    sel->driver.cell->type.in(ctx->id("VCC"), ctx->id("GND")))
                    log_error("slg47910: %s (%s) has a constant select\n", name.c_str(ctx), ci->type.c_str(ctx));
                (ci->type == id_MUXF7 ? f7s : f8s).push_back(ci.get());
                ci->type = ci->type == id_MUXF7 ? id_SLG_MUXF7 : id_SLG_MUXF8;
            }
        }
        // A MUXF8 takes two MUXF7 that nothing else has taken: F7A on I0, F7C on I1.
        for (CellInfo *f8 : f8s) {
            join(f8, f8, MUXF_Z + 2);
            for (auto [port, z] : {std::pair<IdString, int>{id_I0, 0}, {id_I1, 1}}) {
                NetInfo *net = f8->getPort(port);
                CellInfo *f7 = net ? net->driver.cell : nullptr;
                if (f7 == nullptr || f7->type != id_SLG_MUXF7 || f7->cluster != ClusterId())
                    log_error("slg47910: %s takes %s from no MUXF7 of its own\n", f8->name.c_str(ctx),
                              port.c_str(ctx));
                join(f8, f7, MUXF_Z + z);
                join(f8, lut_for(f7, id_I0), 2 * z);
                join(f8, lut_for(f7, id_I1), 2 * z + 1);
            }
            muxes++;
        }
        // A MUXF7 alone is F7A or F7C: its LUTs' slices follow where it is
        // placed (getClusterPlacement), the one on I0 below the one on I1.
        for (CellInfo *f7 : f7s) {
            if (f7->cluster != ClusterId())
                continue;
            f7->cluster = f7->name;
            f7->constr_abs_z = false;
            for (auto [port, z] : {std::pair<IdString, int>{id_I0, 0}, {id_I1, 1}}) {
                CellInfo *lut = lut_for(f7, port);
                lut->cluster = f7->name;
                lut->constr_abs_z = false;
                lut->constr_z = z;
                f7->constr_children.push_back(lut);
            }
            muxes++;
        }
        if (muxes)
            log_info("slg47910: %zu MUXF7, %zu MUXF8\n", f7s.size(), f8s.size());
    }

    bool getClusterPlacement(ClusterId cluster, BelId root_bel,
                             std::vector<std::pair<CellInfo *, BelId>> &placement) const override
    {
        CellInfo *root = getClusterRootCell(cluster);
        if (root->type == id_SLG_MUXF7 && !root->constr_abs_z) {
            // F7A takes slices A and B, F7C slices C and D.
            Loc at = ctx->getBelLocation(root_bel);
            if (ctx->getBelType(root_bel) != id_SLG_MUXF7)
                return false;
            placement.clear();
            placement.emplace_back(root, root_bel);
            for (CellInfo *lut : root->constr_children)
                placement.emplace_back(lut, ctx->getBelByLocation(Loc(at.x, at.y, 2 * (at.z - MUXF_Z) + lut->constr_z)));
            return true;
        }
        if (root->type != id_SLG_CARRY)
            return HimbaechelAPI::getClusterPlacement(cluster, root_bel, placement);
        Loc at = ctx->getBelLocation(root_bel);
        if (ctx->getBelType(root_bel) != id_SLG_CARRY || at.z != CARRY_Z)
            return false;
        std::vector<Loc> column{at};
        placement.clear();
        placement.emplace_back(root, root_bel);
        for (CellInfo *child : root->constr_children) {
            while (int(column.size()) <= child->constr_y) {
                auto up = site_above.find({column.back().x, column.back().y});
                if (up == site_above.end())
                    return false;
                column.push_back(Loc(up->second.first, up->second.second, 0));
            }
            Loc l = column.at(child->constr_y);
            l.z = child->constr_z;
            BelId bel = ctx->getBelByLocation(l);
            if (bel == BelId() || !isValidBelForCellType(child->type, bel))
                return false;
            placement.emplace_back(child, bel);
        }
        return true;
    }

    // A carry bit, its LUT and its flip-flop sit constr_y sites up the column
    // from the chain's foot: sites are not evenly spaced, so the offset is the
    // placed root's, or a column foot's before it is placed.
    Loc getClusterOffset(const CellInfo *cell) const override
    {
        const CellInfo *root = getClusterRootCell(cell->cluster);
        if (root->type == id_SLG_MUXF7 && !root->constr_abs_z)
            return Loc(0, 0, 0);
        if (root->type != id_SLG_CARRY)
            return HimbaechelAPI::getClusterOffset(cell);
        std::pair<int, int> foot = column_foot;
        if (root->bel != BelId())
            foot = {ctx->getBelLocation(root->bel).x, ctx->getBelLocation(root->bel).y};
        std::pair<int, int> site = foot;
        for (int k = 0; k < cell->constr_y && site_above.count(site); k++)
            site = site_above.at(site);
        return Loc(site.first - foot.first, site.second - foot.second, cell->constr_z);
    }

    // Every output pad is driven by a LUT of its own. On silicon a pad shows
    // the complement of what a flip-flop sends it, and a LUT's output arrives
    // complemented wherever it leaves its site, so through a LUT a pad reads
    // true. The level-13 lines a route takes invert too; the bitstream tools
    // take each sink's count back (a pad's in its LUT's table).
    static bool pad_only_lut(const NetInfo *net)
    {
        return net->driver.cell != nullptr && net->driver.cell->type == id_SLG_LUT && net->users.entries() == 1 &&
               (*net->users.begin()).cell->type == id_SLG_IOB;
    }

    void buffer_pads()
    {
        std::vector<std::unique_ptr<CellInfo>> made;
        for (auto &[name, ci] : ctx->cells)
            for (IdString pin : {id_PAD, id_OE}) {
                if (ci->type != id_SLG_IOB || !ci->ports.count(pin) || ci->ports.at(pin).type != PORT_IN)
                    continue;
                NetInfo *net = ci->getPort(pin);
                if (net == nullptr || net->driver.cell == nullptr || pad_only_lut(net))
                    continue;
                auto buf = std::make_unique<CellInfo>(ctx, ctx->idf("%s$buf_%s", name.c_str(ctx), pin.c_str(ctx)),
                                                      id_SLG_LUT);
                buf->params[id_INIT] = Property(0x2ull, 64);
                buf->params[id_LUT_MODE] = Property("LUT5");
                NetInfo *out = ctx->createNet(ctx->idf("%s$buf_%s_o", name.c_str(ctx), pin.c_str(ctx)));
                buf->addInput(id_I0);
                buf->addOutput(id_O);
                ci->disconnectPort(pin);
                buf->connectPort(id_I0, net);
                buf->connectPort(id_O, out);
                ci->connectPort(pin, out);
                made.push_back(std::move(buf));
            }
        for (auto &cell : made)
            ctx->cells[cell->name] = std::move(cell);
    }

    // A LUT input on a constant (a buffer for a constant D, an input Yosys left
    // tied) is folded into the table and disconnected: constants are not routed.
    void fold_constant_inputs()
    {
        const IdString inputs[] = {id_I0, id_I1, id_I2, id_I3, id_I4, id_I5};
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_LUT)
                continue;
            uint64_t init = uint64_t(param(ci.get(), id_INIT));
            for (int k = 0; k < 6; k++) {
                const NetInfo *net = ci->getPort(inputs[k]);
                const CellInfo *driver = net ? net->driver.cell : nullptr;
                if (driver == nullptr || !driver->type.in(ctx->id("VCC"), ctx->id("GND")))
                    continue;
                bool one = driver->type == ctx->id("VCC");
                uint64_t folded = 0;
                for (int addr = 0; addr < 64; addr++)
                    folded |= (init >> (one ? addr | (1 << k) : addr & ~(1 << k)) & 1) << addr;
                init = folded;
                ci->disconnectPort(inputs[k]);
            }
            ci->params[id_INIT] = Property(init, 64);
        }
    }

    // A slice's LUT6 is two LUT5 on its first five inputs (gen): with the
    // sixth tied to 1 (x6_TIE 0) the slice's output is the upper half and its
    // xMUX pin the lower (MUX_X's OX0), as the vendor's packer pairs LUTs (its
    // inst_LUT4O, in 2,165 slices of its builds). Two LUTs that share an
    // input and take five in all become one slice's halves, both rewritten
    // onto the same five: the upper one may hold its flip-flop, the lower one
    // nothing else. A LUT that drives a pad is left alone: it is the pad's
    // own, out by the slice's output.
    void pair_luts()
    {
        static const IdString ports[] = {id_I0, id_I1, id_I2, id_I3, id_I4, id_I5};
        auto inputs = [&](CellInfo *c) {
            std::vector<NetInfo *> nets;
            for (IdString port : ports)
                if (NetInfo *net = c->getPort(port); net && std::find(nets.begin(), nets.end(), net) == nets.end())
                    nets.push_back(net);
            return nets;
        };
        auto own_ff_only = [&](const CellInfo *c) {
            if (c->cluster == ClusterId())
                return true;
            if (c->cluster != c->name)
                return false;
            for (const CellInfo *child : c->constr_children)
                if (child->type != id_SLG_FF)
                    return false;
            return true;
        };
        auto pairable = [&](CellInfo *c) {
            if (c->type != id_SLG_LUT || !own_ff_only(c) || inputs(c).empty() || inputs(c).size() > 5)
                return false;
            if (c->attrs.count(ctx->id("BEL")))
                return false; // placed by the user where it is: not moved into a pair
            const NetInfo *out = c->getPort(id_O);
            if (out == nullptr || out->users.entries() == 0)
                return false;
            for (auto &usr : out->users)
                if (usr.cell->type == id_SLG_IOB)
                    return false;
            return true;
        };
        // Each LUT on the nets it takes, in the order of the union.
        auto rewrite = [&](CellInfo *c, const std::vector<NetInfo *> &onto) {
            uint64_t init = uint64_t(param(c, id_INIT)), made = 0;
            std::vector<int> at(6, -1);
            for (int k = 0; k < 6; k++)
                if (NetInfo *net = c->getPort(ports[k]))
                    at[k] = int(std::find(onto.begin(), onto.end(), net) - onto.begin());
            for (int addr = 0; addr < 64; addr++) {
                int from = 0;
                for (int k = 0; k < 6; k++)
                    if (at[k] >= 0 && (addr >> at[k] & 1))
                        from |= 1 << k;
                made |= (init >> from & 1) << addr;
            }
            std::vector<NetInfo *> taken;
            for (int k = 0; k < 6; k++)
                if (NetInfo *net = c->getPort(ports[k])) {
                    taken.push_back(net);
                    c->disconnectPort(ports[k]);
                }
            for (int j = 0; j < int(onto.size()); j++)
                if (std::find(taken.begin(), taken.end(), onto[j]) != taken.end()) {
                    if (!c->ports.count(ports[j]))
                        c->addInput(ports[j]);
                    c->connectPort(ports[j], onto[j]);
                }
            c->params[id_INIT] = Property(made, 64);
        };
        std::set<const CellInfo *> paired;
        int pairs = 0;
        std::vector<CellInfo *> luts;
        for (auto &[name, ci] : ctx->cells)
            if (pairable(ci.get()))
                luts.push_back(ci.get());
        for (CellInfo *a : luts) {
            if (paired.count(a))
                continue;
            std::vector<NetInfo *> a_in = inputs(a);
            CellInfo *best = nullptr;
            int best_shared = 0;
            for (NetInfo *net : a_in) {
                if (net->users.entries() > 64)
                    continue;
                for (auto &usr : net->users) {
                    CellInfo *b = usr.cell;
                    if (b == a || paired.count(b) || !pairable(b) ||
                        (a->cluster != ClusterId() && b->cluster != ClusterId()))
                        continue;
                    std::vector<NetInfo *> b_in = inputs(b);
                    int shared = 0;
                    for (NetInfo *n : b_in)
                        shared += std::find(a_in.begin(), a_in.end(), n) != a_in.end();
                    if (int(a_in.size() + b_in.size()) - shared <= 5 && shared > best_shared)
                        best = b, best_shared = shared;
                }
            }
            if (best == nullptr)
                continue;
            CellInfo *upper = a->cluster != ClusterId() || best->cluster == ClusterId() ? a : best;
            CellInfo *lower = upper == a ? best : a;
            std::vector<NetInfo *> onto = inputs(upper);
            for (NetInfo *n : inputs(lower))
                if (std::find(onto.begin(), onto.end(), n) == onto.end())
                    onto.push_back(n);
            rewrite(upper, onto);
            rewrite(lower, onto);
            if (upper->cluster == ClusterId()) {
                upper->cluster = upper->name;
                upper->constr_abs_z = false;
                upper->constr_z = 0;
            }
            lower->type = id_SLG_LUTL;
            lower->cluster = upper->name;
            lower->constr_abs_z = false;
            lower->constr_z = LUTL_Z;
            upper->constr_children.push_back(lower);
            paired.insert(upper);
            paired.insert(lower);
            pairs++;
        }
        if (pairs)
            log_info("slg47910: %d pairs of LUTs share a slice\n", pairs);
    }

    // Distributed RAM (RAM32X1S, RAM64X1S, RAM128X1S, RAM32X1D, RAM64X1D,
    // RAM32M) and shift-register LUTs (SRL16E, SRLC32E) pack onto the 40
    // memory-row L1 (RBB6M) sites as SLG_RAM cells.
    void pack_rams()
    {
        std::vector<CellInfo *> rams;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type.in(id_RAM32X1S, id_RAM64X1S, id_RAM128X1S, id_RAM32X1D, id_RAM64X1D, id_RAM32M, id_SRL16E,
                            id_SRLC32E))
                rams.push_back(ci.get());
        if (rams.empty())
            return;

        NetInfo *const_net[2] = {nullptr, nullptr};
        auto get_const = [&](int val) -> NetInfo * {
            if (const_net[val] == nullptr) {
                CellInfo *lut = ctx->createCell(ctx->idf("$ram_const%d", val), id_SLG_LUT);
                lut->params[id_INIT] = Property(val ? 0xFFFFFFFFFFFFFFFFull : 0x0ull, 64);
                lut->params[id_LUT_MODE] = Property("LUT5");
                lut->addOutput(id_O);
                const_net[val] = ctx->createNet(ctx->idf("$ram_const%d_o", val));
                lut->connectPort(id_O, const_net[val]);
            }
            return const_net[val];
        };

        auto prop_to_bits = [](const CellInfo *ci, IdString key, int nbits) -> std::string {
            auto it = ci->params.find(key);
            std::string bits(nbits, '0');
            if (it != ci->params.end()) {
                const Property &p = it->second;
                if (!p.is_string) {
                    for (int i = 0; i < std::min(nbits, int(p.str.size())); i++)
                        if (p.str[i] == Property::S1)
                            bits[i] = '1';
                } else {
                    std::string s = p.as_string();
                    if (s.rfind("0x", 0) == 0 || s.rfind("0X", 0) == 0)
                        s = s.substr(2);
                    int pos = 0;
                    for (int i = int(s.size()) - 1; i >= 0 && pos < nbits; i--) {
                        char ch = s[i];
                        int v = (ch >= '0' && ch <= '9') ? (ch - '0')
                                : (ch >= 'a' && ch <= 'f') ? (10 + ch - 'a')
                                : (ch >= 'A' && ch <= 'F') ? (10 + ch - 'A')
                                : -1;
                        if (v < 0)
                            continue;
                        for (int b = 0; b < 4 && pos < nbits; b++, pos++)
                            bits[pos] = ((v >> b) & 1) ? '1' : '0';
                    }
                }
            }
            return bits;
        };

        auto bits_to_hex = [](const std::string &bits) -> std::string {
            static const char *HEX = "0123456789ABCDEF";
            std::string out = "0x";
            int nbits = int(bits.size());
            for (int i = nbits - 4; i >= 0; i -= 4) {
                int v = (bits[i] == '1') | ((bits[i + 1] == '1') << 1) | ((bits[i + 2] == '1') << 2) |
                        ((bits[i + 3] == '1') << 3);
                out.push_back(HEX[v]);
            }
            return out;
        };

        auto init_to_hex = [&](const CellInfo *ci, int nbits) -> std::string {
            return bits_to_hex(prop_to_bits(ci, id_INIT, nbits));
        };

        static const IdString SL_I[4][5] = {
                {id_A_I0, id_A_I1, id_A_I2, id_A_I3, id_A_I4},
                {id_B_I0, id_B_I1, id_B_I2, id_B_I3, id_B_I4},
                {id_C_I0, id_C_I1, id_C_I2, id_C_I3, id_C_I4},
                {id_D_I0, id_D_I1, id_D_I2, id_D_I3, id_D_I4},
        };
        static const IdString SL_XI[4] = {id_A_XI, id_B_XI, id_C_XI, id_D_XI};
        static const IdString SL_O[4] = {id_O_A, id_O_B, id_O_C, id_O_D};

        auto norm_net = [&](NetInfo *n, int def_const = 0) -> NetInfo * {
            if (n == nullptr)
                return get_const(def_const);
            if (n->driver.cell != nullptr) {
                if (n->driver.cell->type == ctx->id("GND"))
                    return get_const(0);
                if (n->driver.cell->type == ctx->id("VCC"))
                    return get_const(1);
            }
            return n;
        };

        auto wire_in = [&](CellInfo *dst, IdString p, NetInfo *n, int def_const = 0) {
            dst->addInput(p);
            dst->connectPort(p, norm_net(n, def_const));
        };
        auto wire_out = [&](CellInfo *dst, IdString p, NetInfo *n) {
            if (n == nullptr)
                return;
            dst->addOutput(p);
            dst->connectPort(p, n);
        };

        int packed_sites = 0;
        std::vector<IdString> erase_cells;

        for (CellInfo *ci : rams) {
            IdString rtype = ci->type;
            auto take = [&](IdString p) -> NetInfo * {
                NetInfo *n = ci->getPort(p);
                ci->disconnectPort(p);
                return n;
            };

            if (rtype == id_RAM32M) {
                NetInfo *wclk = take(id_WCLK);
                NetInfo *we = take(id_WE);
                if (wclk == nullptr)
                    log_error("slg47910: %s has no WCLK connected\n", ci->name.c_str(ctx));
                bool wclk_inv = param(ci, id_IS_WCLK_INVERTED) != 0;

                static const char *PORT_CH[4] = {"A", "B", "C", "D"};
                static const IdString INIT_ID[4] = {id_INIT_A, id_INIT_B, id_INIT_C, id_INIT_D};
                NetInfo *addr[4][5];
                NetInfo *di[4][2];
                NetInfo *dout[4][2];
                std::string init64[4];
                for (int sl = 0; sl < 4; sl++) {
                    init64[sl] = prop_to_bits(ci, INIT_ID[sl], 64);
                    for (int k = 0; k < 5; k++)
                        addr[sl][k] = take(ctx->idf("ADDR%s[%d]", PORT_CH[sl], k));
                    for (int b = 0; b < 2; b++) {
                        di[sl][b] = take(ctx->idf("DI%s[%d]", PORT_CH[sl], b));
                        dout[sl][b] = take(ctx->idf("DO%s[%d]", PORT_CH[sl], b));
                    }
                }
                // Check the RBB6M 4-I4-pin constraint: WE + ADDR*[4] <= 4 distinct nets.
                NetInfo *we_norm = norm_net(we, 0);
                std::set<NetInfo *> i4_nets;
                i4_nets.insert(we_norm);
                NetInfo *a4_norm[4];
                for (int sl = 0; sl < 4; sl++) {
                    bool port_used = (sl == 3) || dout[sl][0] != nullptr || dout[sl][1] != nullptr;
                    a4_norm[sl] = port_used ? norm_net(addr[sl][4], 0) : nullptr;
                }
                for (int sl = 0; sl < 4; sl++) {
                    if (a4_norm[sl] == nullptr)
                        a4_norm[sl] = a4_norm[3];
                    i4_nets.insert(a4_norm[sl]);
                }
                if (i4_nets.size() > 4)
                    log_error("slg47910: %s (RAM32M) uses %zu distinct nets on WE and ADDR*[4], but an RBB6M site has "
                              "only 4 I4 pins (at least two ports must share ADDR[4])\n",
                              ci->name.c_str(ctx), i4_nets.size());

                for (int bp = 0; bp < 2; bp++) {
                    CellInfo *sub = ctx->createCell(ctx->idf("%s$bp%d", ci->name.c_str(ctx), bp), id_SLG_RAM);
                    sub->params[id_RAM_TYPE] = Property("RAM32M_BP");
                    if (wclk_inv)
                        sub->params[id_IS_WCLK_INVERTED] = Property(1);
                    std::string bp_bits(128, '0');
                    for (int sl = 0; sl < 4; sl++)
                        for (int i = 0; i < 32; i++)
                            bp_bits[32 * sl + i] = init64[sl][2 * i + bp];
                    sub->params[id_INIT] = Property(bits_to_hex(bp_bits));
                    sub->addInput(id_CLK);
                    sub->connectPort(id_CLK, wclk);
                    wire_in(sub, id_WE, we_norm);
                    for (int sl = 0; sl < 4; sl++) {
                        for (int k = 0; k < 4; k++)
                            wire_in(sub, SL_I[sl][k], addr[sl][k]);
                        wire_in(sub, SL_I[sl][4], a4_norm[sl]);
                        wire_in(sub, SL_XI[sl], di[sl][bp]);
                        wire_out(sub, SL_O[sl], dout[sl][bp]);
                    }
                    packed_sites++;
                }
                erase_cells.push_back(ci->name);
                continue;
            }

            if (rtype.in(id_SRL16E, id_SRLC32E)) {
                bool is32 = rtype == id_SRLC32E;
                bool clk_inv = param(ci, id_IS_CLK_INVERTED) != 0;
                std::string init_hex = init_to_hex(ci, is32 ? 32 : 16);
                NetInfo *clk = take(id_CLK);
                NetInfo *ce = take(id_CE);
                NetInfo *d = take(id_D);
                NetInfo *q = take(id_Q);
                NetInfo *a[5] = {};
                if (is32) {
                    NetInfo *q31 = take(id_Q31);
                    if (q31 != nullptr && q31->users.entries() > 0)
                        log_error("slg47910: %s: SRLC32E Q31 output to fabric is not supported\n", ci->name.c_str(ctx));
                    for (int k = 0; k < 5; k++)
                        a[k] = take(ctx->idf("A[%d]", k));
                } else {
                    a[0] = take(id_A0);
                    a[1] = take(id_A1);
                    a[2] = take(id_A2);
                    a[3] = take(id_A3);
                }
                if (clk == nullptr)
                    log_error("slg47910: %s has no CLK connected\n", ci->name.c_str(ctx));

                ci->ports.clear();
                ci->type = id_SLG_RAM;
                ci->params[id_RAM_TYPE] = Property(rtype.str(ctx));
                ci->params[id_INIT] = Property(init_hex);
                if (clk_inv)
                    ci->params[id_IS_CLK_INVERTED] = Property(1);
                ci->addInput(id_CLK);
                ci->connectPort(id_CLK, clk);
                wire_in(ci, id_WE, ce, 1);
                wire_in(ci, id_D_XI, d);
                if (is32) {
                    for (int sl : {2, 3})
                        for (int k = 0; k < 4; k++)
                            wire_in(ci, SL_I[sl][k], a[k]);
                    wire_in(ci, id_C_XI, a[4]);
                    wire_out(ci, id_OMUX_C, q);
                } else {
                    for (int k = 0; k < 4; k++)
                        wire_in(ci, SL_I[3][k], a[k]);
                    wire_out(ci, id_O_D, q);
                }
                packed_sites++;
                continue;
            }

            bool wclk_inv = param(ci, id_IS_WCLK_INVERTED) != 0;
            int nbits = rtype == id_RAM128X1S ? 128 : rtype.in(id_RAM64X1S, id_RAM64X1D) ? 64 : 32;
            std::string init_hex = init_to_hex(ci, nbits);

            NetInfo *wclk = take(id_WCLK);
            NetInfo *we = take(id_WE);
            NetInfo *d = take(id_D);
            NetInfo *a[7] = {take(id_A0), take(id_A1), take(id_A2), take(id_A3),
                             take(id_A4), take(id_A5), take(id_A6)};
            NetInfo *dpra[6] = {take(id_DPRA0), take(id_DPRA1), take(id_DPRA2),
                                take(id_DPRA3), take(id_DPRA4), take(id_DPRA5)};
            NetInfo *o = take(id_O);
            NetInfo *spo = take(id_SPO);
            NetInfo *dpo = take(id_DPO);

            ci->ports.clear();
            ci->type = id_SLG_RAM;
            ci->params[id_RAM_TYPE] = Property(rtype.str(ctx));
            ci->params[id_INIT] = Property(init_hex);
            if (wclk_inv)
                ci->params[id_IS_WCLK_INVERTED] = Property(1);

            if (wclk == nullptr)
                log_error("slg47910: %s has no WCLK connected\n", ci->name.c_str(ctx));
            ci->addInput(id_CLK);
            ci->connectPort(id_CLK, wclk);
            wire_in(ci, id_WE, we);

            if (rtype == id_RAM32X1S) {
                for (int k = 0; k < 5; k++)
                    wire_in(ci, SL_I[3][k], a[k]);
                wire_in(ci, id_D_XI, d);
                wire_out(ci, id_O_D, o);
            } else if (rtype == id_RAM64X1S) {
                for (int sl : {2, 3})
                    for (int k = 0; k < 5; k++)
                        wire_in(ci, SL_I[sl][k], a[k]);
                wire_in(ci, id_C_XI, a[5]);
                wire_in(ci, id_D_XI, d);
                wire_out(ci, id_OMUX_C, o);
            } else if (rtype == id_RAM128X1S) {
                for (int sl = 0; sl < 4; sl++)
                    for (int k = 0; k < 5; k++)
                        wire_in(ci, SL_I[sl][k], a[k]);
                wire_in(ci, id_A_XI, a[5]);
                wire_in(ci, id_B_XI, a[6]);
                wire_in(ci, id_C_XI, a[5]);
                wire_in(ci, id_D_XI, d);
                wire_out(ci, id_OMUX_B, o);
            } else if (rtype == id_RAM32X1D) {
                for (int k = 0; k < 5; k++) {
                    wire_in(ci, SL_I[3][k], a[k]);
                    wire_in(ci, SL_I[2][k], dpra[k]);
                }
                wire_in(ci, id_C_XI, d);
                wire_in(ci, id_D_XI, d);
                wire_out(ci, id_O_D, spo);
                wire_out(ci, id_O_C, dpo);
            } else if (rtype == id_RAM64X1D) {
                for (int sl : {2, 3})
                    for (int k = 0; k < 5; k++)
                        wire_in(ci, SL_I[sl][k], a[k]);
                for (int sl : {0, 1})
                    for (int k = 0; k < 5; k++)
                        wire_in(ci, SL_I[sl][k], dpra[k]);
                wire_in(ci, id_A_XI, dpra[5]);
                wire_in(ci, id_B_XI, d);
                wire_in(ci, id_C_XI, a[5]);
                wire_in(ci, id_D_XI, d);
                wire_out(ci, id_OMUX_C, spo);
                wire_out(ci, id_OMUX_A, dpo);
            }
            packed_sites++;
        }
        for (IdString cn : erase_cells)
            ctx->cells.erase(cn);
        if (packed_sites > int(memory_sites.size()))
            log_error("slg47910: design needs %d memory sites (RAM/SRL), but SLG47910 has only %zu\n", packed_sites,
                      memory_sites.size());
        log_info("slg47910: packed %d distributed RAM / SRL memory site(s)\n", packed_sites);
    }

    void pack() override
    {
        for (auto &[name, ci] : ctx->cells) {
            std::string type = ci->type.str(ctx);
            bool supported_ram = ci->type.in(id_RAM32X1S, id_RAM64X1S, id_RAM128X1S, id_RAM32X1D, id_RAM64X1D,
                                             id_RAM32M, id_SRL16E, id_SRLC32E);
            if ((type.rfind("MUXF", 0) == 0 && type != "MUXF7" && type != "MUXF8") ||
                (type.rfind("RAM", 0) == 0 && !supported_ram) ||
                (type.rfind("SRL", 0) == 0 && !supported_ram) || type.rfind("RAMB", 0) == 0 ||
                type.rfind("PLL", 0) == 0 || type.rfind("MMCM", 0) == 0)
                log_error("slg47910: %s (%s) is not supported yet\n",
                          name.c_str(ctx), type.c_str());
        }
        read_pins();
        scan_pll();
        pack_io();
        pack_rams();
        pack_luts();
        pack_ffs();
        pack_fabric_clocks();
        pack_inverted_clocks();
        pack_iob_ffs();
        pack_muxf();
        pack_carry();
        pair_ffs();
        buffer_pads();
        fold_constant_inputs();
        h.replace_constants(CellTypePort(id_SLG_LUT, id_O), CellTypePort(id_SLG_LUT, id_O),
                            {{id_INIT, Property(0xFFFFFFFFFFFFFFFFull, 64)}}, {{id_INIT, Property(0x0ull, 64)}});
        pair_luts();
        cap_slices();
        time_inverted_clocks();
    }

    // The four nodes of a slice's input pool each feed several slices of the
    // sites around: a site with every slice full leaves its neighbours fewer to
    // route through. So the placer fills sites as far as the design needs, as
    // the vendor's does (its packer packs densely past half the chip,
    // HIGH_DENSITY_PACKING_RBB_THR 50): two slices a site while the logic
    // takes at most four fifths of them, then three or four. A slice holds a
    // LUT, or two flip-flops of their own; a carry chain or a MUXF8 fills
    // its sites, four bits a site.
    void cap_slices()
    {
        int luts = 0, ffs = 0, carry = 0, muxf8 = 0, rams = 0, sites = 0;
        for (BelId bel : ctx->getBels())
            sites += ctx->getBelType(bel) == id_SLG_CARRY && ctx->getBelLocation(bel).z == CARRY_Z;
        for (auto &[name, ci] : ctx->cells) {
            carry += ci->type == id_SLG_CARRY;
            muxf8 += ci->type == id_SLG_MUXF8;
            rams += ci->type == id_SLG_RAM;
            if (ci->cluster != ClusterId() && getClusterRootCell(ci->cluster)->type.in(id_SLG_CARRY, id_SLG_MUXF8))
                continue;
            luts += ci->type == id_SLG_LUT;
            ffs += ci->type == id_SLG_FF &&
                   (ci->cluster == ClusterId() || getClusterRootCell(ci->cluster)->type != id_SLG_LUT);
        }
        num_rams = rams;
        int demand = luts + (ffs + 1) / 2, free = sites - (carry + 3) / 4 - muxf8 - rams;
        slices = std::clamp((5 * demand + 4 * free - 1) / (4 * std::max(free, 1)), 2, 4);
        log_info("slg47910: %d slices of logic in %d sites: at most %d slices a site\n", demand, free, slices);
    }

    // ---- validity ----

    bool isValidBelForCellType(IdString cell_type, BelId bel) const override
    {
        return ctx->getBelType(bel) == cell_type;
    }

    // ---- timing ----

    // A bel of a memory site's logic (gen/slg47910_gen.py's BEL_FLAG_MEMORY).
    static constexpr uint32_t BEL_FLAG_MEMORY = 0x100;
    int lut_m = -1, lutl_m = -1, ff_timing = -1;

    // A LUT placed in a memory site takes the memory layer's arcs: the vendor
    // times its LUTs 0.4-1.1 ns slower after routing (timing.json's LUT_M).
    // A LUT whose output feeds back into it is a latch (the flow's
    // latch_map.v, as the vendor builds one): that input times no path.
    bool getCellDelay(const CellInfo *cell, IdString fromPort, IdString toPort, DelayQuad &delay) const override
    {
        if (cell->type.in(id_SLG_LUT, id_SLG_LUTL) && cell->getPort(fromPort) != nullptr &&
            cell->getPort(fromPort) == cell->getPort(toPort))
            return false;
        if (cell->bel != BelId() && (cell->type == id_SLG_LUT || cell->type == id_SLG_LUTL) &&
            (chip_bel_info(ctx->chip_info, cell->bel).flags & BEL_FLAG_MEMORY))
            return ctx->lookup_cell_delay(cell->type == id_SLG_LUT ? lut_m : lutl_m, fromPort, toPort, delay);
        return HimbaechelAPI::getCellDelay(cell, fromPort, toPort, delay);
    }
    TimingPortClass getPortTimingClass(const CellInfo *cell, IdString port, int &clockInfoCount) const override
    {
        auto it = bram_arcs.find({cell->name, port});
        if (it != bram_arcs.end()) {
            clockInfoCount = 1;
            return it->second.out ? TMG_REGISTER_OUTPUT : TMG_REGISTER_INPUT;
        }
        if (iob_ff_port(cell, port)) {
            clockInfoCount = 1;
            return port == id_IN0 ? TMG_REGISTER_OUTPUT : TMG_REGISTER_INPUT;
        }
        if (cell->type == id_SLG_IOB && port.in(id_WCLK, id_RCLK, id_CLK))
            return TMG_CLOCK_INPUT;
        if (port == id_clk_timed && id_clk_timed != IdString())
            return TMG_CLOCK_INPUT;
        return HimbaechelAPI::getPortTimingClass(cell, port, clockInfoCount);
    }
    TimingClockingInfo getPortClockingInfo(const CellInfo *cell, IdString port, int index) const override
    {
        TimingClockingInfo info = clocking_info(cell, port, index);
        if (info.clock_port == id_CLK && cell->ports.count(id_clk_timed)) {
            info.clock_port = id_clk_timed;
            info.edge = info.edge == RISING_EDGE ? FALLING_EDGE : RISING_EDGE;
        }
        return info;
    }
    TimingClockingInfo clocking_info(const CellInfo *cell, IdString port, int index) const
    {
        if (iob_ff_port(cell, port)) {
            const auto *arcs = ctx->lookup_cell_seq_timings(ff_timing, port == id_IN0 ? id_Q : id_D);
            NPNR_ASSERT(arcs != nullptr && arcs->ssize() > 0);
            const auto &arc = (*arcs)[0];
            TimingClockingInfo info;
            info.clock_port = id_CLK;
            info.edge = RISING_EDGE;
            info.setup = DelayPair(arc.setup.fast_min, arc.setup.slow_max);
            info.hold = DelayPair(arc.hold.fast_min, arc.hold.slow_max);
            info.clockToQ = DelayQuad(arc.clk_q.fast_min, arc.clk_q.slow_max);
            return info;
        }
        auto it = bram_arcs.find({cell->name, port});
        if (it == bram_arcs.end())
            return HimbaechelAPI::getPortClockingInfo(cell, port, index);
        TimingClockingInfo info;
        info.clock_port = it->second.clock;
        info.edge = it->second.edge;
        if (it->second.out)
            info.clockToQ = DelayQuad(it->second.delay);
        else
            info.setup = DelayPair(it->second.delay);
        info.hold = DelayPair(0);
        return info;
    }
    IdString getBelBucketForCellType(IdString cell_type) const override { return cell_type; }

    static bool ff_type_is(const CellInfo *ci, const char *a, const char *b)
    {
        auto it = ci->params.find(id_FF_TYPE);
        return it != ci->params.end() && (it->second.as_string() == a || it->second.as_string() == b);
    }

    const CellInfo *bound_at(Loc at, int z) const
    {
        return ctx->getBoundBelCell(ctx->getBelByLocation(Loc(at.x, at.y, z)));
    }

    bool isBelLocationValid(BelId bel, bool explain_invalid) const override
    {
        // A bel left empty is checked too: a flip-flop moved away can leave
        // the other of its slice taking D from the fabric, one more net on
        // the I5 pins.
        if (!ctx->getBelType(bel).in(id_SLG_LUT, id_SLG_LUTL, id_SLG_FF, id_SLG_CARRY, id_SLG_MUXF7, id_SLG_MUXF8,
                                     id_SLG_RAM))
            return true;
        Loc at = ctx->getBelLocation(bel);
        auto fail = [&](const char *why) {
            if (explain_invalid)
                log_warning("slg47910: (%d,%d): %s\n", at.x, at.y, why);
            return false;
        };
        BelId ram_bel = ctx->getBelByLocation(Loc(at.x, at.y, RAM_Z));
        const CellInfo *ram = ram_bel != BelId() ? ctx->getBoundBelCell(ram_bel) : nullptr;
        if (ram != nullptr) {
            for (int k = 0; k < 3; k++)
                if (bound_at(at, MUXF_Z + k) != nullptr)
                    return fail("distributed RAM owns its memory site exclusively");
            for (int sl = 0; sl < 4; sl++)
                if (bound_at(at, sl) || bound_at(at, FF_Z + sl) || bound_at(at, OFF_Z + sl) ||
                    bound_at(at, CARRY_Z + sl) || bound_at(at, LUTL_Z + sl))
                    return fail("distributed RAM owns its memory site exclusively");
            return true;
        }
        // Keep at least num_rams of the 40 memory (L1) sites free of logic so
        // placer_heap cannot starve SLG_RAM cells of empty L1 sites.
        if (num_rams > 0 && memory_site_set.count({at.x, at.y})) {
            auto site_has_logic = [&](Loc s) {
                for (int k = 0; k < 3; k++)
                    if (bound_at(s, MUXF_Z + k) != nullptr)
                        return true;
                for (int sl = 0; sl < 4; sl++)
                    if (bound_at(s, sl) || bound_at(s, FF_Z + sl) || bound_at(s, OFF_Z + sl) ||
                        bound_at(s, CARRY_Z + sl) || bound_at(s, LUTL_Z + sl))
                        return true;
                return false;
            };
            if (site_has_logic(at)) {
                int used_mem_by_logic = 0;
                for (Loc ms : memory_sites)
                    if (bound_at(ms, RAM_Z) == nullptr && site_has_logic(ms))
                        used_mem_by_logic++;
                if (used_mem_by_logic > int(memory_sites.size()) - num_rams)
                    return fail("memory site reserved for distributed RAM");
            }
        }
        int busy = 0;
        bool logic = false;
        std::set<const NetInfo *> i5;
        std::vector<const CellInfo *> ffs;
        const CellInfo *mux_of[4] = {};
        for (int k = 0; k < 3; k++)
            mux_of[MUXF_SLICE[k]] = bound_at(at, MUXF_Z + k);
        for (int sl = 0; sl < 4; sl++) {
            const CellInfo *lut = bound_at(at, sl), *ff = bound_at(at, FF_Z + sl), *off = bound_at(at, OFF_Z + sl),
                           *carry = bound_at(at, CARRY_Z + sl), *mux = mux_of[sl], *lower = bound_at(at, LUTL_Z + sl);
            // A carry chain or a MUXF8 fills its site.
            for (const CellInfo *c : {lut, ff, off, carry})
                logic |= c && (c->cluster == ClusterId() ||
                               !getClusterRootCell(c->cluster)->type.in(id_SLG_CARRY, id_SLG_MUXF8));
            busy += lut || ff || off;
            // XI (MUX_xI) brings in one thing: a wide mux's select, a carry's G
            // (a constant one too: MUX_xI holds it), or the flip-flops' D from
            // the fabric -- the second's but where it takes the first's Q --
            // when both take the same net (emit_sdc.py).
            std::set<const NetInfo *> ff_xi;
            if (ff && ff->cluster == ClusterId())
                ff_xi.insert(ff->getPort(id_D));
            if (off && !(ff && off->getPort(id_D) == ff->getPort(id_Q)))
                ff_xi.insert(off->getPort(id_D));
            ff_xi.erase(nullptr);
            if (ff_xi.size() > 1 || int(carry != nullptr) + int(mux != nullptr) + int(!ff_xi.empty()) > 1)
                return fail("two cells want one slice's XI");
            std::set<const NetInfo *> xi = ff_xi;
            if (carry)
                xi.insert(carry->getPort(id_DI));
            if (mux)
                xi.insert(mux->getPort(id_S));
            xi.erase(nullptr);
            // one xMUX pin: the second flip-flop's Q, the carry's sum or
            // carry, a wide mux, or the LUT's lower half
            if (int(off != nullptr) + int(carry != nullptr) + int(mux != nullptr) + int(lower != nullptr) > 1)
                return fail("two cells want one slice's xMUX pin");
            i5.insert(xi.begin(), xi.end());
            if (lut)
                i5.insert(lut->getPort(id_I5));
            for (const CellInfo *f : {ff, off})
                if (f) {
                    ffs.push_back(f);
                    i5.insert(f->getPort(id_CE));
                    i5.insert(f->getPort(id_R));
                }
        }
        // As many slices as the design needs (cap_slices); a carry chain
        // fills its sites (its bits take few inputs each).
        if (logic && busy > slices)
            return fail("more slices in use than the design needs");
        // The site's four I5 pins bring in every LUT's I5, every XI, the
        // enable and the set/reset.
        i5.erase(nullptr);
        if (i5.size() > 4)
            return fail("more than four nets on the I5 pins");
        // One clock, one enable and one set/reset for the site's eight
        // flip-flops, acting on the clock or at once (QasyncSRen) for all.
        for (const CellInfo *f : ffs) {
            if (f->getPort(id_CLK) != ffs.front()->getPort(id_CLK))
                return fail("two clocks");
            if (f->getPort(id_CE) != ffs.front()->getPort(id_CE))
                return fail("two enables");
            if (f->getPort(id_R) != ffs.front()->getPort(id_R))
                return fail("two set/resets");
            if (f->getPort(id_R) && ff_type_is(f, "FDCE", "FDPE") != ff_type_is(ffs.front(), "FDCE", "FDPE"))
                return fail("a synchronous and an asynchronous set/reset");
        }
        return true;
    }

    // A pad is only the sink of the net its output cell takes: not a way
    // through the pad. And no net takes a line an output pad's enable rests on
    // (gen: REST pips): there the enable follows no net, and moved off it a
    // pad lets go.
    bool checkPipAvailForNet(PipId pip, const NetInfo *net) const override
    {
        if (resting.count(IdString(chip_pip_info(ctx->chip_info, pip).type)))
            return false;
        WireId dst = ctx->getPipDstWire(pip);
        if (ctx->getWireType(dst) == id_PAD) {
            if (net == nullptr)
                return false;
            for (auto &usr : net->users)
                for (WireId w : ctx->getNetinfoSinkWires(net, usr))
                    if (w == dst)
                        return true;
            return false;
        }
        return true;
    }

    void preRoute() override
    {
        // The pip types of the lines the output pads' enables rest on.
        std::set<std::pair<int, int>> outputs;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_IOB && ci->bel != BelId() && ci->ports.count(id_PAD) &&
                ci->ports.at(id_PAD).type == PORT_IN) {
                Loc at = ctx->getBelLocation(ci->bel);
                outputs.insert({at.x, at.y});
            }
        pool<IdString> seen;
        for (PipId pip : ctx->getPips()) {
            IdString type(chip_pip_info(ctx->chip_info, pip).type);
            if (!seen.insert(type).second)
                continue;
            std::string s = type.str(ctx);
            if (s.compare(0, 5, "REST:") != 0)
                continue;
            for (size_t i = 5; i < s.size();) {
                size_t comma = s.find(',', i), end = std::min(s.find(';', i), s.size());
                if (outputs.count({std::stoi(s.substr(i, comma - i)), std::stoi(s.substr(comma + 1, end - comma - 1))}))
                    resting.insert(type);
                i = end + 1;
            }
        }
        // A pad on the edge can need a detour far out of its net's box.
        ctx->settings[ctx->id("router2/bbMargin/x")] = std::string("8");
        ctx->settings[ctx->id("router2/bbMargin/y")] = std::string("8");
    }

    // ---- what the bitstream tools take ----

    // Which site pin (`SPI_<k>` in, `SPO_<k>` out) a wire is, or -1.
    int pin_of(WireId w, const char *prefix) const
    {
        if (w == WireId())
            return -1;
        std::string type = ctx->getWireType(w).str(ctx);
        size_t n = strlen(prefix);
        return type.compare(0, n, prefix) == 0 ? std::stoi(type.substr(n)) : -1;
    }
    WireId uphill_bound(WireId sink) const
    {
        if (sink == WireId())
            return WireId();
        for (PipId pip : ctx->getPipsUphill(sink))
            if (ctx->getBoundPipNet(pip) != nullptr)
                return ctx->getPipSrcWire(pip);
        return WireId();
    }
    WireId downhill_bound(WireId source) const
    {
        if (source == WireId())
            return WireId();
        for (PipId pip : ctx->getPipsDownhill(source))
            if (ctx->getBoundPipNet(pip) != nullptr)
                return ctx->getPipDstWire(pip);
        return WireId();
    }
    // The site pin a bel's input comes in by (through XI, for a D or a carry's G).
    int in_pin(BelId bel, IdString port) const
    {
        WireId w = uphill_bound(ctx->getBelPinWire(bel, port));
        if (w != WireId() && ctx->getWireType(w) == id_XI)
            w = uphill_bound(w);
        return pin_of(w, "SPI_");
    }
    // The net on a port, or the constant the cell holds it at (`key`)
    std::string net_of(const CellInfo *ci, IdString port, const char *key = nullptr) const
    {
        const NetInfo *net = ci->getPort(port);
        if (net == nullptr && key != nullptr)
            return text(ci, ctx->id(key));
        return net ? net->name.str(ctx) : "";
    }
    int64_t param(const CellInfo *ci, IdString key, int64_t otherwise = 0) const
    {
        auto it = ci->params.find(key);
        return it == ci->params.end() ? otherwise : it->second.as_int64();
    }
    std::string text(const CellInfo *ci, IdString key) const
    {
        auto it = ci->params.find(key);
        return it == ci->params.end() ? "" : it->second.as_string();
    }

    // The clock domain a pad's output is retimed on: a row-31 pad's output
    // passes a register on one of the two domains (bl4 wl26). The vendor puts
    // it on the domain of the flip-flops behind the pad, on domain 1 when they
    // are of both (its build of counters on W0 and W1, 2026-11-17); on
    // silicon an output on the other domain's clock stops while it does. With
    // none behind it (a pad, a constant, what the chip states) it goes on the
    // oscillator's, the one clock that always runs: the vendor writes domain
    // 1 there, where in a design clocked from W0 alone an output of ours
    // stays 0 (PLL_LOCK to GPIO8, 2026-11-17).
    int output_domain(const CellInfo *iob, const std::map<std::string, int> &domains) const
    {
        std::vector<const NetInfo *> todo{iob->getPort(id_PAD)};
        pool<IdString> seen;
        int domain = -1;
        while (!todo.empty()) {
            const NetInfo *net = todo.back();
            todo.pop_back();
            if (net == nullptr || net->driver.cell == nullptr || !seen.insert(net->driver.cell->name).second)
                continue;
            const CellInfo *ci = net->driver.cell;
            if (ci->type == id_SLG_IOB)
                continue;
            if (ci->type.in(id_SLG_FF, id_SLG_RAM)) {
                auto it = domains.find(net_of(ci, id_CLK));
                domain = std::max(domain, it == domains.end() ? 0 : it->second);
                continue;
            }
            for (auto &[name, port] : ci->ports)
                if (port.type == PORT_IN)
                    todo.push_back(port.net);
        }
        return domain < 0 ? clock_domain("W0") : domain;
    }

    void emit_placement()
    {
        std::ofstream f(ctx->args.options.at("placement").as<std::string>());
        struct Clock
        {
            std::string net, token, side;
            int domain = 0;
        };
        std::map<std::string, Clock> clocks;
        for (auto &[name, ci] : ctx->cells)
            if (ci->type == id_SLG_CLKIN && ci->bel != BelId()) {
                Clock c;
                c.net = net_of(ci.get(), id_PAD);
                c.token = text(ci.get(), id_CLK_TOKEN);
                c.side = text(ci.get(), id_CLK_SIDE);
                c.domain = int(param(ci.get(), id_CLK_DOMAIN));
                clocks[c.net] = c;
            }

        f << "{\n\"luts\": [";
        bool first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_LUT || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"x\":" << loc.x
              << ",\"y\":" << loc.y << ",\"slice\":" << loc.z << ",\"init\":" << (uint64_t)param(ci.get(), id_INIT);
            // the lower half's LUT, on the same pins (I5 tied to 1 picks this one)
            if (const CellInfo *lower = bound_at(loc, LUTL_Z + loc.z))
                f << ",\"lower\":\"" << json_escape(lower->name.str(ctx))
                  << "\",\"init_lower\":" << (uint64_t)param(lower, id_INIT);
            f << ",\"pins\":[";
            first = false;
            static const IdString pins[] = {id_I0, id_I1, id_I2, id_I3, id_I4, id_I5};
            for (int k = 0; k < 6; k++)
                f << (k ? "," : "") << in_pin(ci->bel, pins[k]);
            f << "]}";
        }

        f << "\n],\n\"ffs\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_FF || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            std::string clk_net = net_of(ci.get(), id_CLK);
            Clock clock = clocks.count(clk_net) ? clocks.at(clk_net) : Clock();
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"x\":" << loc.x
              << ",\"y\":" << loc.y << ",\"slice\":" << loc.z % 4 << ",\"slot\":\""
              << (loc.z >= OFF_Z ? "OXQ" : "XQ") << "\",\"ff_type\":\""
              << text(ci.get(), id_FF_TYPE) << "\",\"init\":" << param(ci.get(), id_INIT)
              << ",\"d_pin\":" << in_pin(ci->bel, id_D) << ",\"clk_pin\":" << in_pin(ci->bel, id_CLK)
              << ",\"ce_pin\":" << in_pin(ci->bel, id_CE) << ",\"sr_pin\":" << in_pin(ci->bel, id_R)
              << ",\"clk_domain\":" << clock.domain << ",\"clk_token\":\"" << clock.token << "\",\"clk_side\":\""
              << clock.side << "\",\"clk_net\":\"" << json_escape(clk_net) << "\",\"ce_net\":\""
              << json_escape(net_of(ci.get(), id_CE, "CE_CONST")) << "\",\"sr_net\":\""
              << json_escape(net_of(ci.get(), id_R, "R_CONST"))
              << "\",\"is_c_inverted\":" << param(ci.get(), id_IS_C_INVERTED)
              << ",\"is_r_inverted\":" << param(ci.get(), id_IS_R_INVERTED)
              << ",\"is_s_inverted\":" << param(ci.get(), id_IS_S_INVERTED)
              << ",\"is_d_inverted\":" << param(ci.get(), id_IS_D_INVERTED);
            // The one-hot select of what drives D. MUX_XQ (aq1_sel): the slice's
            // LUT (X_RAW, the vendor's default), the carry's sum (S_BIT) or XI;
            // slice D drops EXTRA_IN, so its bits sit one lower. MUX_OXQ
            // (oaq_sel) of a second flip-flop: XI, the first flip-flop's Q or the
            // lower half (OX0).
            WireId src = uphill_bound(ctx->getBelPinWire(ci->bel, id_D));
            IdString from = src != WireId() ? ctx->getWireType(src) : IdString();
            if (loc.z >= OFF_Z)
                f << ",\"oaq_sel\":" << (from == ctx->id("FFQ") ? 2 : from == id_LUTLO ? 4 : 1) << "}";
            else {
                int abc_bit = from == id_LUTO ? 5 : from == id_CYO ? 4 : 1;
                int field_bit = (loc.z % 4 == 3) ? abc_bit - 1 : abc_bit;
                f << ",\"aq1_sel\":" << (1 << field_bit) << "}";
            }
            first = false;
        }

        f << "\n],\n\"carries\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_CARRY || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            // What leaves by the slice's xMUX pin (MUX_X): the sum, the carry, or neither.
            auto out = [&](IdString port) {
                WireId w = downhill_bound(ctx->getBelPinWire(ci->bel, port));
                return w != WireId() && pin_of(w, "SPO_") >= 0;
            };
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"x\":" << loc.x
              << ",\"y\":" << loc.y << ",\"slice\":" << loc.z - CARRY_Z
              << ",\"ci\":" << param(ci.get(), id_CI_CONST, -1) << ",\"di\":" << param(ci.get(), id_DI_CONST, -1)
              << ",\"di_pin\":" << in_pin(ci->bel, id_DI) << ",\"xmux\":\""
              << (out(id_O) ? "S" : out(id_CO) ? "C" : "") << "\"}";
            first = false;
        }

        f << "\n],\n\"muxfs\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (!ci->type.in(id_SLG_MUXF7, id_SLG_MUXF8) || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            WireId out = downhill_bound(ctx->getBelPinWire(ci->bel, id_O));
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"x\":" << loc.x
              << ",\"y\":" << loc.y << ",\"slice\":" << MUXF_SLICE[loc.z - MUXF_Z]
              << ",\"sel_pin\":" << in_pin(ci->bel, id_S) << ",\"xmux\":" << (pin_of(out, "SPO_") >= 0) << "}";
            first = false;
        }

        f << "\n],\n\"rams\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_RAM || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            std::string clk_net = net_of(ci.get(), id_CLK);
            Clock clock = clocks.count(clk_net) ? clocks.at(clk_net) : Clock();
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"x\":" << loc.x
              << ",\"y\":" << loc.y << ",\"ram_type\":\"" << text(ci.get(), id_RAM_TYPE) << "\",\"init\":\""
              << text(ci.get(), id_INIT) << "\",\"clk_domain\":" << clock.domain << ",\"clk_token\":\"" << clock.token
              << "\",\"clk_side\":\"" << clock.side << "\",\"clk_net\":\"" << json_escape(clk_net)
              << "\",\"we_pin\":" << in_pin(ci->bel, id_WE) << ",\"m5_pins\":[" << in_pin(ci->bel, id_A_I4) << ","
              << in_pin(ci->bel, id_B_I4) << "," << in_pin(ci->bel, id_C_I4) << "," << in_pin(ci->bel, id_D_I4)
              << "],\"xi_pins\":[" << in_pin(ci->bel, id_A_XI) << "," << in_pin(ci->bel, id_B_XI) << ","
              << in_pin(ci->bel, id_C_XI) << "," << in_pin(ci->bel, id_D_XI) << "]}";
            first = false;
        }

        f << "\n],\n\"clocks\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_CLKIN || ci->bel == BelId())
                continue;
            std::string port = name.str(ctx).substr(5);
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"port\":\""
              << json_escape(port) << "\",\"net\":\"" << json_escape(net_of(ci.get(), id_PAD)) << "\",\"token\":\""
              << text(ci.get(), id_CLK_TOKEN) << "\",\"side\":\"" << text(ci.get(), id_CLK_SIDE)
              << "\",\"domain\":" << param(ci.get(), id_CLK_DOMAIN) << ",\"inverted\":" << param(ci.get(), id_CLK_INV)
              << "}";
            first = false;
        }

        f << "\n],\n\"held_controls\": [";
        first = true;
        for (auto &h : held_controls) {
            f << (first ? "\n" : ",\n") << "  {\"x\":" << h.x << ",\"y\":" << h.y << ",\"out\":" << h.out
              << ",\"value\":" << h.value << ",\"bram\":" << int(is_bram_pad(h.y, h.x)) << "}";
            first = false;
        }
        f << "\n],\n\"bram_clocks\": [";
        first = true;
        for (auto &b : bram_clocks) {
            f << (first ? "\n" : ",\n") << "  {\"mux\":" << b.mux << ",\"token\":\"" << b.token << "\"}";
            first = false;
        }
        f << "\n],\n\"brams\": \"" << std::string(bram_blocks.begin(), bram_blocks.end()) << "\"";
        f << ",\n\"gpio_config\": [";
        first = true;
        for (auto &[gidx, cfg] : gpio_configs) {
            f << (first ? "\n" : ",\n") << "  {\"gpio\":" << gidx << ",\"pullup\":" << cfg.pullup
              << ",\"drive\":" << cfg.drive << ",\"open_drain\":" << cfg.open_drain << "}";
            first = false;
        }
        f << "\n]";
        std::map<std::string, int> domains;
        for (auto &[net, c] : clocks)
            domains[net] = c.domain;
        f << ",\n\"iobs\": [";
        first = true;
        for (auto &[name, ci] : ctx->cells) {
            if (ci->type != id_SLG_IOB || ci->bel == BelId())
                continue;
            Loc loc = ctx->getBelLocation(ci->bel);
            // A pad drives (its PAD, or only its OE: a pad of driven chip
            // controls) or only reads (IN0, IN1).
            PortType type = ci->ports.count(id_PAD) || ci->ports.count(id_OE) ? PORT_IN : PORT_OUT;
            const char *dir = type == PORT_IN ? "output" : "input";
            WireId pad = ctx->getBelPinWire(ci->bel, id_PAD);
            WireId route = uphill_bound(uphill_bound(pad));
            WireId oe = uphill_bound(uphill_bound(ctx->getBelPinWire(ci->bel, id_OE)));
            bool out_ff = param(ci.get(), id_OUT_FF) != 0;
            bool in_ff = param(ci.get(), id_IN_FF) != 0;
            int out_dom = 0;
            if (out_ff && iob_out_ff_clk.count(ci->name)) {
                std::string cnet = iob_out_ff_clk.at(ci->name)->name.str(ctx);
                out_dom = domains.count(cnet) ? domains.at(cnet) : 0;
            } else if (type == PORT_IN) {
                out_dom = output_domain(ci.get(), domains);
            }
            int in_dom = 0;
            if (in_ff && iob_in_ff_clk.count(ci->name)) {
                std::string cnet = iob_in_ff_clk.at(ci->name)->name.str(ctx);
                in_dom = domains.count(cnet) ? domains.at(cnet) : 0;
            }
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"gx\":" << loc.x
              << ",\"gy\":" << loc.y << ",\"dir\":\"" << dir << "\",\"pad_in_pin\":" << in_pin(ci->bel, id_PAD)
              << ",\"pad_in_sm\":\""
              << (route == WireId() ? "" : ctx->getWireName(route).str(ctx)) << "\",\"net\":\""
              << json_escape(net_of(ci.get(), id_PAD)) << "\",\"control\":" << int(ci->attrs.count(ctx->id("CONTROL")))
              << ",\"bram\":" << int(is_bram_pad(loc.y, loc.x))
              << ",\"oe_sm\":\"" << (oe == WireId() ? "" : ctx->getWireName(oe).str(ctx)) << "\",\"oe_net\":\""
              << json_escape(net_of(ci.get(), id_OE)) << "\",\"domain\":" << out_dom
              << ",\"out_ff\":" << int(out_ff) << ",\"in_ff\":" << int(in_ff) << ",\"in_ff_domain\":" << in_dom
              << ",\"inputs\":[";
            // the pad's inputs the fabric reads (what it reads, what the chip states)
            bool any = false;
            for (int k = 0; k < 2; k++)
                if (ci->getPort(k ? id_IN1 : id_IN0) != nullptr)
                    f << (any ? "," : "") << k, any = true;
            f << "]}";
            first = false;
        }
        f << "\n]\n}\n";
    }

    void emit_routing()
    {
        std::ofstream f(ctx->args.options.at("routing").as<std::string>());
        f << "{\"nets\": [";
        bool first = true;
        for (auto &[name, net] : ctx->nets) {
            std::string pips;
            for (auto &w : net->wires) {
                PipId pip = w.second.pip;
                if (pip == PipId())
                    continue;
                pips += (pips.empty() ? "" : ",") + std::string("[\"") +
                        json_escape(ctx->getWireName(ctx->getPipSrcWire(pip)).str(ctx)) + "\",\"" +
                        json_escape(ctx->getWireName(ctx->getPipDstWire(pip)).str(ctx)) + "\",\"" +
                        IdString(chip_pip_info(ctx->chip_info, pip).type).str(ctx) + "\"]";
            }
            if (pips.empty())
                continue;
            f << (first ? "\n" : ",\n") << "  {\"name\":\"" << json_escape(name.str(ctx)) << "\",\"pips\":[" << pips
              << "]}";
            first = false;
        }
        f << "\n]}\n";
    }

    void postRoute() override
    {
        if (ctx->args.options.count("placement"))
            emit_placement();
        if (ctx->args.options.count("routing"))
            emit_routing();
        time_other_corners();
    }

    // The design is placed and routed at one corner (-o speed=..., the vendor's worst case when not given).
    // The same routes are timed at the other corners too, so a build shows its Fmax at each: the
    // worst case, which every chip meets, and the typical, which a chip at room temperature reaches.
    void time_other_corners()
    {
        const SpeedGradePOD *timed = ctx->speed_grade;
        log_info("slg47910: placed and routed at corner %s\n", IdString(timed->name).c_str(ctx));
        for (const auto &grade : ctx->chip_info->speed_grades) {
            if (&grade == timed || grade.cell_types.ssize() != timed->cell_types.ssize())
                continue;
            ctx->speed_grade = &grade;
            TimingAnalyser tmg(ctx);
            tmg.setup_only = false;
            tmg.with_clock_skew = true;
            tmg.setup(false, false, true);
            for (auto &[clock, fmax] : tmg.get_timing_result().clock_fmax)
                log_info("slg47910: at corner %s: Max frequency for clock '%s': %.2f MHz\n",
                         IdString(grade.name).c_str(ctx), clock.c_str(ctx), fmax.achieved);
        }
        ctx->speed_grade = timed;
    }

  private:
    HimbaechelHelpers h;
    pool<IdString> resting;
    int slices = 2;
    int num_rams = 0;
    std::vector<Loc> memory_sites;
    std::set<std::pair<int, int>> memory_site_set;
    std::map<std::pair<int, int>, std::pair<int, int>> site_above;
    std::pair<int, int> column_foot;
};

struct SlgArch : HimbaechelArch
{
    SlgArch() : HimbaechelArch("slg47910"){};
    bool match_device(const std::string &device) override { return device == "slg47910"; }
    std::unique_ptr<HimbaechelAPI> create(const std::string &device) override { return std::make_unique<SlgImpl>(); }
} slgArch;

} // namespace

NEXTPNR_NAMESPACE_END
