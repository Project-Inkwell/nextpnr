/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2019-2023  gatecat <gatecat@ds0.me>
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 */

#include <boost/algorithm/string.hpp>
#include <regex>

#include "extra_data.h"
#include "himbaechel_api.h"
#include "log.h"
#include "nextpnr.h"
#include "util.h"

#include "xilinx.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"
#include <queue>

NEXTPNR_NAMESPACE_BEGIN

// #define DEBUG_VALIDITY
#ifdef DEBUG_VALIDITY
#define DBG() log_info("invalid: %s %d\n", __FILE__, __LINE__)
#else
#define DBG()
#endif

bool XilinxImpl::xc7_logic_tile_valid(IdString tile_type, const LogicTileStatus &lts) const
{
    const bool is_usplus = boost::starts_with(ctx->args.device, "xcku");
    bool is_slicem = (tile_type == id_CLBLM_L) || (tile_type == id_CLBLM_R) || (tile_type == ctx->id("CLEM")) ||
                     (tile_type == ctx->id("CLEM_R"));
    const int addr_lane = is_usplus ? 7 : 3;
    bool tile_is_memory = false;
    if (lts.cells[(addr_lane << 4) | BEL_6LUT] != nullptr && get_tags(lts.cells[(addr_lane << 4) | BEL_6LUT])->lut.is_memory)
        tile_is_memory = true;
    bool small_memory = false;
    if (lts.cells[(addr_lane << 4) | BEL_5LUT] != nullptr && get_tags(lts.cells[(addr_lane << 4) | BEL_5LUT])->lut.is_memory)
        small_memory = true;
    NetInfo *wclk = nullptr;
    // polarity of the write clock: the half-slice clock inverter is shared with the flipflops
    bool wclk_inv = false;

    // SLICEM-only guard, run UNCONDITIONALLY (not behind the per-eight dirty
    // cache in the loop below).  A distributed-RAM / SRL LUT (is_memory /
    // is_srl) is legal only in a SLICEM.  The dirty-gated loop leaves this
    // unchecked whenever a tile is validated while clean, so the placer /
    // legaliser can strand a memory/SRL LUT in a SLICEL -- surfacing much
    // later as an unroutable "Pin 'DI1'/'WE' of bel ... has no associated
    // wire".  A cheap O(16) scan here closes that hole for both the 6LUT
    // and 5LUT bels.  (Port of nextpnr-xilinx arch_place.cc.)
    if (is_usplus && is_slicem) {
        NetInfo *site_we = nullptr, *site_wclk = nullptr;
        bool site_wclk_inv = false;
        for (int i = 0; i < 8; i++) {
            for (int k = 0; k < 2; k++) {
                auto lut = get_tags(lts.cells[(i << 4) | (BEL_6LUT + k)]);
                if (lut == nullptr || (!lut->lut.is_memory && !lut->lut.is_srl))
                    continue;
                if (lut->lut.we != nullptr) {
                    if (site_we == nullptr)
                        site_we = lut->lut.we;
                    else if (site_we != lut->lut.we)
                        return false;
                }
                if (lut->lut.wclk != nullptr) {
                    if (site_wclk == nullptr) {
                        site_wclk = lut->lut.wclk;
                        site_wclk_inv = lut->lut.wclk_inv;
                    } else if (site_wclk != lut->lut.wclk || site_wclk_inv != lut->lut.wclk_inv)
                        return false;
                }
            }
        }
    }
    if (!is_slicem) {
        for (int i = 0; i < 8; i++) {
            auto l6 = get_tags(lts.cells[(i << 4) | BEL_6LUT]);
            auto l5 = get_tags(lts.cells[(i << 4) | BEL_5LUT]);
            bool l6_needs_slicem = l6 != nullptr && (l6->lut.is_memory || l6->lut.is_srl);
            bool l5_needs_slicem = l5 != nullptr && (l5->lut.is_memory || l5->lut.is_srl);
            if (l6_needs_slicem || l5_needs_slicem)
                return false;
        }
    }
    // A 5LUT bel has neither an A6 input nor a second output; a cell there
    // must not use either.  Enforce UNCONDITIONALLY -- the dirty-gated loop
    // below caches past this, letting the legaliser strand a 6-input LUT on
    // a 5LUT ("No wire found for port A6/O6").  Memory/SRL LUTs are exempt:
    // they legitimately draw many ports (address + DI + WE) and the SLICEM
    // guard above already constrains them.  Reject only what the 5LUT bel
    // PHYSICALLY cannot provide: a 6th input or a second output.  A single-
    // output cell whose port happens to be NAMED O6 is NOT invalid here:
    // that is the documented pre-fixup state of every carry DI feed-through
    // (pack_carry constrains them to the 5LUT bel with the output still
    // called O6, and fixup_placement() renames it to O5 after placement).
    //  (Port of nextpnr-xilinx arch_place.cc.)
    for (int i = 0; i < 8; i++) {
        CellInfo *l5c = lts.cells[(i << 4) | BEL_5LUT];
        if (l5c == nullptr)
            continue;
        auto l5 = get_tags(l5c);
        if (l5 == nullptr)
            continue;
        bool is_memory_or_srl = l5->lut.is_memory || l5->lut.is_srl;
        if (is_memory_or_srl)
            continue;
        bool needs_a6_or_second_output =
                l5->lut.input_count > 5 || l5->lut.output_count == 2 || l5c->getPort(id_A6) != nullptr;
        if (needs_a6_or_second_output)
            return false;
    }
    // Per-position site-exit (OUTMUX) budget, run UNCONDITIONALLY.  Each
    // letter position has exactly ONE selectable output pin ([A-D]MUX: O5,
    // XOR = carry O, CY = carry CO, A5Q, ...) besides the dedicated O6 pin
    // and the FF's Q.  The packer/legaliser could co-locate a 5LUT with
    // fabric consumers, a carry whose O feeds an off-position FF (or
    // fabric), and more -- each needing that one pin.  The router then
    // inherits an unroutable site: "Failed to route arc ... CARRY4_O3 to
    // AFFMUX_OUT".  Reject any position with more than one OUTMUX claimant
    // so the legaliser keeps searching instead.
    //  (Port of nextpnr-xilinx arch_place.cc.)
    CellInfo *cy8 = lts.cells[BEL_CARRY8];
    for (int h = 0; h < 2; h++) {
        CellInfo *cy = cy8 ? cy8 : lts.cells[(h << 6) | BEL_CARRY4];
        auto cy_tags = get_tags(cy);
        for (int k = 0; k < 4; k++) {
            int eighth = h * 4 + k;
            int cy_idx = cy8 ? eighth : k;
            CellInfo *l6c = lts.cells[(eighth << 4) | BEL_6LUT];
            CellInfo *l5c = lts.cells[(eighth << 4) | BEL_5LUT];
            CellInfo *ff1c = lts.cells[(eighth << 4) | BEL_FF];
            CellInfo *ff2c = lts.cells[(eighth << 4) | BEL_FF2];
            auto l5_tags = get_tags(l5c);
            auto ff1_tags = get_tags(ff1c), ff2_tags = get_tags(ff2c);
            // in-position sinks that do NOT need the OUTMUX
            auto is_local_sink = [&](const PortRef &usr, NetInfo *net) {
                bool feeds_main_ff = ff1c != nullptr && usr.cell == ff1c && ff1_tags->ff.d == net; // via xFFMUX
                bool feeds_5ff = ff2c != nullptr && usr.cell == ff2c && ff2_tags->ff.d == net;     // via xFF5MUX
                bool feeds_carry = cy != nullptr && usr.cell == cy;                                 // S/DI/CIN
                bool feeds_lut_in_position = (l6c != nullptr && usr.cell == l6c) ||
                                             (l5c != nullptr && usr.cell == l5c); // routethru cases
                return feeds_main_ff || feeds_5ff || feeds_carry || feeds_lut_in_position;
            };
            auto has_external_user = [&](NetInfo *net) {
                if (net == nullptr)
                    return false;
                for (auto &usr : net->users)
                    if (!is_local_sink(usr, net))
                        return true;
                return false;
            };
            int claims = 0;
            // O5 of a used 5LUT (O6 has its own pin; DI feed-throughs and
            // in-position FF feeds are local)
            bool is_plain_5lut = l5c != nullptr && l5_tags != nullptr && !l5_tags->lut.only_drives_carry &&
                                 !l5_tags->lut.is_memory && !l5_tags->lut.is_srl;
            bool o5_leaves_position = is_plain_5lut && has_external_user(l5_tags->lut.output_sigs[0]);
            if (o5_leaves_position)
                claims++;
            bool has_carry = cy != nullptr && cy_tags != nullptr;
            if (has_carry) {
                // carry sum O_k beyond the in-position FF
                if (has_external_user(cy_tags->carry.out_sigs[cy_idx]))
                    claims++;
                // carry CO_k beyond the chain continuation
                NetInfo *co = cy_tags->carry.cout_sigs[cy_idx];
                if (co != nullptr) { // an unused CO claims nothing
                    for (auto &usr : co->users) {
                        // the chain continuation (k==3 or 7) uses the dedicated COUT
                        const bool is_chain_continuation =
                                usr.cell != nullptr && usr.cell->type.in(id_CARRY4, id_CARRY8) && usr.port == id_CIN;
                        if (is_chain_continuation)
                            continue;
                        if (is_local_sink(usr, co))
                            continue;
                        claims++;
                        break;
                    }
                }
            }
            // 5FF Q has no dedicated pin: fabric consumers go through OUTMUX
            if (ff2c != nullptr) {
                NetInfo *q2 = ff2c->getPort(id_Q);
                bool ff5_q_is_used = q2 != nullptr && !q2->users.empty();
                if (ff5_q_is_used)
                    claims++;
            }
            bool outmux_oversubscribed = claims > 1;
            if (outmux_oversubscribed) {
                DBG();
                return false;
            }
        }
    }

    // Check eight-tiles (mostly LUT-related validity)
    for (int i = 0; i < 8; i++) {
        if (lts.eights[i].dirty) {
            lts.eights[i].dirty = false;
            lts.eights[i].valid = false;

            auto lut6 = get_tags(lts.cells[(i << 4) | BEL_6LUT]);
            auto lut5 = get_tags(lts.cells[(i << 4) | BEL_5LUT]);

            // Check 6LUT
            if (lut6) {
                if (!is_slicem && (lut6->lut.is_memory || lut6->lut.is_srl)) {
                    DBG();
                    return false;
                } // Memory and SRLs only valid in SLICEMs
                if (!is_usplus && lut6->lut.is_srl && (i >= 4)) {
                    DBG();
                    return false;
                }
                if (lut6->lut.is_memory || lut6->lut.is_srl) {
                    if (wclk == nullptr) {
                        wclk = lut6->lut.wclk;
                        wclk_inv = lut6->lut.wclk_inv;
                    } else {
                        const bool wclk_differs = lut6->lut.wclk != wclk;
                        const bool wclk_polarity_differs = lut6->lut.wclk_inv != wclk_inv;
                        if (wclk_differs || wclk_polarity_differs) {
                            DBG();
                            return false;
                        }
                    }
                }
                if (lut5) {
                    // Can't mix memory and non-memory
                    if (lut6->lut.is_memory != lut5->lut.is_memory || lut6->lut.is_srl != lut5->lut.is_srl) {
                        DBG();
                        return false;
                    }
                    // SRL16E pairs are exempt from the input/output sharing
                    // checks below: their address pins are constant-tied and
                    // shared by construction (Vivado packs two SRL16Es per
                    // slot routinely).  (Port of nextpnr-xilinx.)
                    bool srl_pair = lut6->lut.is_srl && lut5->lut.is_srl;
                    // If all 6 inputs or 2 outputs are used, 5LUT can't also be present
                    bool lut6_uses_whole_lut = lut6->lut.input_count == 6 || lut6->lut.output_count == 2;
                    bool lut6_excludes_lut5 = !srl_pair && lut6_uses_whole_lut;
                    if (lut6_excludes_lut5) {
                        DBG();
                        return false;
                    }
                    // The pair shares A1-A5 (A6 is tied high), so together they may read at most
                    // 5 distinct nets: fixup_placement gives each one a pin.  Counted as distinct
                    // nets, not as matching pin pairs, which a net on two pins of one LUT counts
                    // twice (a 6-net pair then passed here and failed connectPort there).
                    const bool must_share_inputs = !srl_pair && (lut6->lut.input_count + lut5->lut.input_count) > 5;
                    if (must_share_inputs) {
                        std::set<const NetInfo *> nets;
                        for (int j = 0; j < lut6->lut.input_count; j++) {
                            const bool pin_has_net = lut6->lut.input_sigs[j] != nullptr;
                            if (pin_has_net)
                                nets.insert(lut6->lut.input_sigs[j]);
                        }
                        for (int k = 0; k < lut5->lut.input_count; k++) {
                            const bool pin_has_net = lut5->lut.input_sigs[k] != nullptr;
                            if (pin_has_net)
                                nets.insert(lut5->lut.input_sigs[k]);
                        }
                        const bool more_than_five_nets = nets.size() > 5;
                        if (more_than_five_nets) {
                            DBG();
                            return false;
                        }
                    }
                }
            }
            if (lut5 != nullptr) {
                if (!is_slicem && (lut5->lut.is_memory || lut5->lut.is_srl)) {
                    DBG();
                    return false; // Memory and SRLs only valid in SLICEMs
                }
                if (lut5->lut.is_srl) {
                    if (wclk == nullptr) {
                        wclk = lut5->lut.wclk;
                        wclk_inv = lut5->lut.wclk_inv;
                    } else {
                        const bool wclk_differs = lut5->lut.wclk != wclk;
                        const bool wclk_polarity_differs = lut5->lut.wclk_inv != wclk_inv;
                        if (wclk_differs || wclk_polarity_differs) {
                            DBG();
                            return false;
                        }
                    }
                }
                // 5LUT can use at most 5 inputs and 1 output
                if (lut5->lut.input_count > 5 || lut5->lut.output_count == 2) {
                    DBG();
                    return false; // Memory and SRLs only valid in SLICEMs
                }
            }

            // Check (over)usage ofX inputs
            NetInfo *x_net = nullptr;
            if (lut6) {
                x_net = lut6->lut.di2_net;
            }

            CellInfo *mux_cell = nullptr;
            // Eights A, C, E, G: F7MUX uses X input
            if (i == 0 || i == 2 || i == 4 || i == 6)
                mux_cell = lts.cells[i << 4 | BEL_F7MUX];
            // Eights B, F: F8MUX uses X input
            if (i == 1 || i == 5)
                mux_cell = lts.cells[(i - 1) << 4 | BEL_F8MUX];
            // Eight D: F9MUX uses DX input (UltraScale+)
            if (i == 3)
                mux_cell = lts.cells[BEL_F9MUX];
            auto mux = get_tags(mux_cell);
            if (mux) {
                if (!x_net)
                    x_net = mux->mux.sel;
                else if (x_net != mux->mux.sel) {
                    DBG();
                    return false; // conflict between existing X use and mux select
                }
            }

            CellInfo *out_fmux_cell = nullptr;
            if (boost::starts_with(ctx->args.device, "xcku")) {
                // UltraScale+ SLICEL/SLICEM: F7MUX -> B/D/F/H, F8MUX -> C/G, F9MUX -> E
                if (i == 1 || i == 3 || i == 5 || i == 7)
                    out_fmux_cell = lts.cells[((i - 1) << 4) | BEL_F7MUX];
                if (i == 2 || i == 6)
                    out_fmux_cell = lts.cells[((i - 2) << 4) | BEL_F8MUX];
                if (i == 4)
                    out_fmux_cell = lts.cells[BEL_F9MUX];
            } else {
                // 7-series: Subslices A, C: F7MUX connects to F7F8 out
                if (i == 0 || i == 2 || i == 4 || i == 6)
                    out_fmux_cell = lts.cells[(i << 4) | BEL_F7MUX];
                // Subslices B: F8MUX connects to F7F8 out
                if (i == 1 || i == 5)
                    out_fmux_cell = lts.cells[(i - 1) << 4 | BEL_F8MUX];
            }

            CellInfo *carry_cell = lts.cells[BEL_CARRY8] ? lts.cells[BEL_CARRY8] : lts.cells[((i / 4) << 6) | BEL_CARRY4];
            int carry_idx = lts.cells[BEL_CARRY8] ? i : (i % 4);
            auto carry4 = get_tags(carry_cell);

            if (carry4 != nullptr && carry4->carry.x_sigs[carry_idx] != nullptr) {
                if (x_net == nullptr)
                    x_net = carry4->carry.x_sigs[carry_idx];
                else if (x_net != carry4->carry.x_sigs[carry_idx]) {
                    DBG();
                    return false;
                }
            }

            // FF1 might use X, if it isn't driven directly
            CellInfo *ff1_cell = lts.cells[i << 4 | BEL_FF];
            auto ff1 = get_tags(ff1_cell);
            bool ff1_uses_x = false;
            if (ff1 != nullptr && ff1->ff.d != nullptr && ff1->ff.d->driver.cell != nullptr) {
                auto &drv = ff1->ff.d->driver;
                // Direct feed shapes reach the main FF without the X pin:
                // LUT O6/O5, F7/F8 mux out, or THIS position's CARRY O/CO via
                // the XOR/CY xFFMUX paths.  The position check matters: an FF
                // fed by another position's carry output must NOT pass as
                // "direct" here, because position A's FFMUX cannot see O3.
                bool driven_by_this_slice_carry = carry4 && drv.cell == carry_cell;
                bool driven_by_own_position_carry =
                        driven_by_this_slice_carry &&
                        (carry4->carry.out_sigs[carry_idx] == ff1->ff.d || carry4->carry.cout_sigs[carry_idx] == ff1->ff.d);
                bool ff1_fed_directly = (drv.cell == lts.cells[(i << 4) | BEL_6LUT] && drv.port != id_MC31) ||
                                        drv.cell == lts.cells[(i << 4) | BEL_5LUT] || drv.cell == out_fmux_cell ||
                                        driven_by_own_position_carry;
                if (ff1_fed_directly) {
                    // Direct, OK
                } else {
                    // With the direct feeds excluded, a carry driver can only
                    // be ANOTHER position's output of this very slice's carry.
                    // There is no realizable path: this position's xFFMUX sees
                    // only its own O/CO, and the X input comes from the fabric
                    // -- whose source would be this same site, an exit-and-
                    // reenter the router does not model for intra-site arcs
                    // ("Failed to route arc ... CARRY4_O2 to AFFMUX_OUT").
                    // Flat reject; the FF is placeable in any OTHER slice via
                    // a normal fabric route.  (Port of nextpnr-xilinx.)
                    if (driven_by_this_slice_carry) {
                        DBG();
                        return false;
                    }
                    // Indirect, must use X input
                    ff1_uses_x = true;
                    if (x_net == nullptr)
                        x_net = ff1->ff.d;
                    else if (x_net != ff1->ff.d) {
                        DBG();
                        return false;
                    }
                }
            }

            // FF2 might use X, if it isn't driven directly
            auto ff2 = get_tags(lts.cells[i << 4 | BEL_FF2]);
            if (ff2 != nullptr && ff2->ff.d != nullptr && ff2->ff.d->driver.cell != nullptr) {
                auto &drv = ff2->ff.d->driver;
                // The 5FF's only X-free feed is its own position's O5
                bool driven_by_this_slice_carry = carry4 && drv.cell == carry_cell;
                if (drv.cell == lts.cells[(i << 4) | BEL_5LUT]) {
                    // Direct, OK
                } else {
                    // The 5FF's D mux sees only O5 and the X bypass -- a carry
                    // output can NEVER reach it directly, at any position, and
                    // via X it would need the same exit-and-reenter the router
                    // does not model.  Flat reject (same class as the main-FF
                    // case above).  (Port of nextpnr-xilinx.)
                    if (driven_by_this_slice_carry) {
                        DBG();
                        return false;
                    }
                    // Indirect, must use X input (7-series) or _I bypass input (UltraScale+).
                    // On UltraScale+, FFMUX*2.BYP shares the lane's _I pin (A_I..H_I)
                    // with LUT.DI1, so a bypass-fed FF2 cannot co-pack with a LUT-RAM/SRL
                    // whose DI1 carries a different net.
                    if (is_usplus) {
                        NetInfo *di1 = (lut6 && lut6->lut.di1_net) ? lut6->lut.di1_net
                                                                   : (lut5 ? lut5->lut.di1_net : nullptr);
                        if (di1 != nullptr && di1 != ff2->ff.d) {
                            DBG();
                            return false;
                        }
                    } else {
                        if (x_net == nullptr)
                            x_net = ff2->ff.d;
                        else if (x_net != ff2->ff.d) {
                            DBG();
                            return false;
                        }
                    }
                }
            }

            // Legalisation fix (xc7): when the main FF (BEL_FF) takes its D
            // from the X bypass (indirect) AND the column's secondary "5" FF
            // (BEL_FF2) is also placed, the router fails to bind the main FF's
            // input MUX (xFFMUX) from X -- it silently leaves the main FF's D
            // floating (observed via physical sim: the bypass-fed AFF's D = X,
            // corrupting an LFSR).  Forbid that co-pack so the placer
            // separates the two FFs.  (Port of nextpnr-xilinx.)
            bool bypass_fed_ff_shares_with_5ff = ff1_uses_x && ff2 != nullptr;
            if (bypass_fed_ff_shares_with_5ff) {
                DBG();
                return false;
            }

            // collision with top address bits
            if (tile_is_memory && !small_memory) {
                auto top_lut = get_tags(lts.cells[(addr_lane << 4) | BEL_6LUT]);
                if (top_lut) {
                    if ((i == addr_lane - 1) && x_net != top_lut->lut.address_msb[0]) {
                        DBG();
                        return false;
                    }
                    if ((i == addr_lane - 2) && x_net != top_lut->lut.address_msb[1]) {
                        DBG();
                        return false;
                    }
                }
            }

            bool mux_output_used = false;
            NetInfo *out5 = nullptr;
            if (lut6 != nullptr && lut6->lut.output_count == 2)
                out5 = lut6->lut.output_sigs[1];
            else if (lut5 != nullptr && !lut5->lut.only_drives_carry)
                out5 = lut5->lut.output_sigs[0];
            if (out5 != nullptr && (out5->users.entries() > 1 ||
                                    ((ff1 == nullptr || out5 != ff1->ff.d) && (ff2 == nullptr || out5 != ff2->ff.d)))) {
                mux_output_used = true;
            }

            if (carry4 != nullptr && carry4->carry.out_sigs[i % 4] != nullptr) {
                NetInfo *o = carry4->carry.out_sigs[i % 4];
                if (o->users.entries() > 1 || (ff1 == nullptr || o != ff1->ff.d)) {
                    if (mux_output_used) {
                        DBG();
                        return false; // Memory and SRLs only valid in SLICEMs
                    }
                    mux_output_used = true;
                }
            }
            // A carry CO with fabric (or other) consumers also claims the
            // subslice's single output mux.  This check stops the placer from
            // co-locating a CARRY4 CO and a 5FF into an unroutable slot.
            // CO3 leaves on the dedicated COUT->CIN spine, so only its
            // non-CIN users count; CO0..CO2 can only reach the fabric
            // through the output mux at all.  (Port of nextpnr-xilinx.)
            bool carry_co_is_used = carry4 != nullptr && carry4->carry.cout_sigs[i % 4] != nullptr;
            if (carry_co_is_used) {
                NetInfo *co = carry4->carry.cout_sigs[i % 4];
                bool co_uses_mux = false;
                bool co_is_chain_output = (i % 4) == 3;
                if (co_is_chain_output) {
                    for (auto &usr : co->users)
                        if (usr.port != id_CIN)
                            co_uses_mux = true;
                } else {
                    co_uses_mux = !co->users.empty();
                }
                if (co_uses_mux) {
                    if (mux_output_used) {
                        DBG();
                        return false;
                    }
                    mux_output_used = true;
                }
            }
            if (out_fmux_cell != nullptr) {
                auto out_fmux = get_tags(out_fmux_cell);
                NetInfo *f7f8 = out_fmux->mux.out;
                if (f7f8 != nullptr && (f7f8->users.entries() > 1 || ((ff1 == nullptr || f7f8 != ff1->ff.d)))) {
                    if (mux_output_used) {
                        DBG();
                        return false; // Memory and SRLs only valid in SLICEMs
                    }
                    mux_output_used = true;
                }
            }
            if (ff2 != nullptr) {
                if (mux_output_used) {
                    DBG();
                    return false; // Memory and SRLs only valid in SLICEMs
                }
                mux_output_used = true;
            }

            lts.eights[i].valid = true;
        } else if (!lts.eights[i].valid) {
            DBG();
            return false;
        }
    }
    // Check half-tiles
    for (int i = 0; i < 2; i++) {
        if (lts.halfs[i].dirty) {
            lts.halfs[i].valid = false;
            bool found_ff[2] = {false, false};
            if (i == 0 && wclk == nullptr) {
                // Need to check wclk too
                for (int z = 4 * i; z < 4 * (i + 1); z++) {
                    for (int k = 0; k < 2; k++) {
                        auto lut = get_tags(lts.cells[z << 4 | (BEL_6LUT + k)]);
                        if (!lut)
                            continue;
                        if (!lut->lut.is_memory && !lut->lut.is_srl)
                            continue;
                        if (lut->lut.wclk != nullptr) {
                            wclk = lut->lut.wclk;
                            wclk_inv = lut->lut.wclk_inv;
                            break;
                        }
                    }
                }
            }
            // The WEMUX driving the SRL/DRAM WE pin is shared across the
            // bottom half of a SLICEM, so all memory/SRL cells in that half
            // must agree on the WE net.  Without this check, two SRLs/DRAMs
            // from independent write-enable domains can both be placed into
            // the same SLICEM half and then fail routing on
            // SITEWIRE/SLICE_*/WEMUX_OUT.  (Port of nextpnr-xilinx ccfae5ae,
            // from gatecat/nextpnr-xilinx#98.)
            if (i == 0 || is_usplus) {
                NetInfo *we = nullptr;
                const int z_lo = is_usplus ? 0 : 4 * i;
                const int z_hi = is_usplus ? 8 : 4 * (i + 1);
                for (int z = z_lo; z < z_hi; z++) {
                    for (int k = 0; k < 2; k++) {
                        auto lut = get_tags(lts.cells[z << 4 | (BEL_6LUT + k)]);
                        bool lut_is_absent = lut == nullptr;
                        if (lut_is_absent)
                            continue;
                        bool lut_is_not_memory_or_srl = !lut->lut.is_memory && !lut->lut.is_srl;
                        if (lut_is_not_memory_or_srl)
                            continue;
                        bool lut_has_no_we = lut->lut.we == nullptr;
                        if (lut_has_no_we)
                            continue;
                        bool we_not_yet_recorded = we == nullptr;
                        bool we_disagrees_with_recorded = we != lut->lut.we;
                        if (we_not_yet_recorded) {
                            we = lut->lut.we;
                        } else if (we_disagrees_with_recorded) {
                            DBG();
                            return false;
                        }
                    }
                }
            }
            NetInfo *clk = nullptr, *sr = nullptr, *ce = nullptr;
            bool clkinv = false, srinv = false, islatch = false, ffsync = false;
            for (int z = 4 * i; z < 4 * (i + 1); z++) {
                for (int k = 0; k < 2; k++) {
                    auto ff = get_tags(lts.cells[z << 4 | (BEL_FF + k)]);
                    if (ff == nullptr)
                        continue;
                    if (ff->ff.is_latch && k == 1) {
                        DBG();
                        return false;
                    }
                    if (found_ff[0] || found_ff[1]) {
                        if (ff->ff.clk != clk) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.sr != sr) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.ce != ce) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.is_clkinv != clkinv) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.is_srinv != srinv) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.is_latch != islatch) {
                            DBG();
                            return false;
                        }
                        if (ff->ff.ffsync != ffsync) {
                            DBG();
                            return false;
                        }
                    } else {
                        clk = ff->ff.clk;
                        const bool ff_in_the_memory_half = !is_usplus && i == 0 && wclk != nullptr;
                        const bool ff_clock_is_not_wclk = clk != wclk;
                        const bool ff_polarity_is_not_wclk = ff->ff.is_clkinv != wclk_inv;
                        if (ff_in_the_memory_half && (ff_clock_is_not_wclk || ff_polarity_is_not_wclk)) {
                            DBG();
                            return false;
                        }
                        sr = ff->ff.sr;
                        ce = ff->ff.ce;
                        clkinv = ff->ff.is_clkinv;
                        srinv = ff->ff.is_srinv;
                        islatch = ff->ff.is_latch;
                        ffsync = ff->ff.ffsync;
                    }
                    found_ff[k] = true;
                }
            }
            lts.halfs[i].valid = true;
        } else if (!lts.halfs[i].valid) {
            DBG();
            return false;
        }
    }
    return true;
}

// Validity is decided for the whole tile, so the bel a check stops at can be an empty one.  Name the
// cells instead: those without any one of which the tile would be legal, or all of them when no single
// cell is to blame.
void XilinxImpl::explain_invalid_logic_tile(BelId bel) const
{
    // Validity is per tile and the caller asks per bel: say it once per tile.
    const bool tile_already_explained = explained_tiles.count(bel.tile) != 0;
    if (tile_already_explained)
        return;
    explained_tiles.insert(bel.tile);
    const LogicTileStatus &lts = *tile_status.at(bel.tile).lts;
    std::vector<CellInfo *> cells, culprits;
    for (CellInfo *ci : lts.cells) {
        const bool slot_is_used = ci != nullptr;
        if (slot_is_used)
            cells.push_back(ci);
    }
    for (CellInfo *ci : cells) {
        LogicTileStatus without = lts;
        for (auto &slot : without.cells) {
            const bool slot_holds_this_cell = slot == ci;
            if (slot_holds_this_cell)
                slot = nullptr;
        }
        for (auto &eight : without.eights)
            eight.dirty = true;
        for (auto &half : without.halfs)
            half.dirty = true;
        const bool tile_is_legal_without_it = xc7_logic_tile_valid(bel_tile_type(bel), without);
        if (tile_is_legal_without_it)
            culprits.push_back(ci);
    }
    const bool no_single_cell_is_to_blame = culprits.empty();
    if (no_single_cell_is_to_blame)
        culprits = cells;
    std::string names;
    for (CellInfo *ci : culprits)
        names += stringf("%s'%s' (%s)", names.empty() ? "" : ", ", ctx->nameOf(ci), ctx->nameOfBel(ci->bel));
    // Under --force the placer goes on after a failed check and only warns; a
    // nonfatal error here would still make the run exit with 1.
    const bool the_run_goes_on = ctx->force;
    if (the_run_goes_on)
        log_warning("illegal placement in logic tile %s: %s\n", ctx->getBelName(bel)[0].c_str(ctx), names.c_str());
    else
        log_nonfatal_error("illegal placement in logic tile %s: %s\n", ctx->getBelName(bel)[0].c_str(ctx),
                           names.c_str());
}

bool XilinxImpl::isBelLocationValid(BelId bel, bool explain_invalid) const
{
    const bool tile_is_closed_to_new_cells = !frozen_tiles.empty() && frozen_tiles.count(bel.tile) != 0;
    if (tile_is_closed_to_new_cells) {
        // a cell that would be new in a closed tile: the design did not pin it there
        auto would_be_a_new_cell = [&](CellInfo *ci) { return ci != nullptr && ci->attrs.count(id_BEL) == 0; };
        const bool bel_is_in_a_logic_tile = is_logic_tile(bel);
        const bool bel_is_in_a_bram_tile = is_bram_tile(bel);
        if (bel_is_in_a_logic_tile) {
            const bool the_logic_tile_has_a_status = tile_status.at(bel.tile).lts != nullptr;
            if (the_logic_tile_has_a_status) {
                for (CellInfo *ci : tile_status.at(bel.tile).lts->cells) {
                    const bool this_would_be_a_new_cell = would_be_a_new_cell(ci);
                    if (this_would_be_a_new_cell)
                        return false;
                }
            }
        } else if (bel_is_in_a_bram_tile) {
            const bool the_bram_tile_has_a_status = tile_status.at(bel.tile).bts != nullptr;
            if (the_bram_tile_has_a_status) {
                for (CellInfo *ci : tile_status.at(bel.tile).bts->cells) {
                    const bool this_would_be_a_new_cell = would_be_a_new_cell(ci);
                    if (this_would_be_a_new_cell)
                        return false;
                }
            }
        }
    }
    if (is_logic_tile(bel)) {
        if (!tile_status.at(bel.tile).lts)
            return true;
        const bool tile_is_valid = xc7_logic_tile_valid(bel_tile_type(bel), *tile_status.at(bel.tile).lts);
        const bool explain_the_illegal_tile = !tile_is_valid && explain_invalid;
        if (explain_the_illegal_tile)
            explain_invalid_logic_tile(bel);
        return tile_is_valid;
    } else if (is_bram_tile(bel)) {
        const auto &bts = tile_status.at(bel.tile).bts;
        if (!bts)
            return true;
        auto onehot = [&](CellInfo *a, CellInfo *b, CellInfo *c) {
            return (((a != nullptr) ? 1 : 0) + ((b != nullptr) ? 1 : 0) + ((c != nullptr) ? 1 : 0)) <= 1;
        };
        // Only one type of BRAM cell at any given location
        if (!onehot(bts->cells[BEL_RAMFIFO36], bts->cells[BEL_RAM36], bts->cells[BEL_FIFO36])) {
            DBG();
            return false;
        }
        if (!onehot(bts->cells[BEL_RAMFIFO18_L], bts->cells[BEL_RAM18_L], bts->cells[BEL_FIFO18_L])) {
            DBG();
            return false;
        }
        // 18-bit BRAMs cannot be used whilst 36-bit is used
        if (bts->cells[BEL_RAMFIFO36] || bts->cells[BEL_RAM36] || bts->cells[BEL_FIFO36]) {
            for (int i = 4; i < 12; i++)
                if (bts->cells[i]) {
                    DBG();
                    return false;
                }
        }
    } else if (ctx->getBelType(bel) == id_BUFCE_BUFCE) {
        CellInfo *ci = ctx->getBoundBelCell(bel);
        if (ci != nullptr && !ci->attrs.count(id_LOC) && !ci->attrs.count(id_BEL)) {
            // BUFGCE_HDIO only drives its own HDIO clock region (no VDISTR spine);
            // keep unconstrained BUFG/BUFGCE cells on full-chip CMT_L BUFGCE sites
            // whose clock track reaches a coded fabric leaf clock.
            if (bel_tile_type(bel).str(ctx) == "RCLK_HDIO")
                return false;
            if (!bufce_can_reach_leaf(bel))
                return false;
            if (track_held_by_bufg_gt(bel))
                return false;
        }
        if (ci != nullptr && cmt_clk_in_conflict(bel))
            return false;
    } else if (ctx->getBelType(bel) == id_BUFGCTRL) {
        CellInfo *ci = ctx->getBoundBelCell(bel);
        if (ci != nullptr && cmt_clk_in_conflict(bel))
            return false;
    }
    return true;
}

WireId XilinxImpl::cmt_shared_clk_in(BelId bel, IdString pin) const
{
    auto key = std::make_pair(bel, pin);
    auto it = cmt_clk_in_cache.find(key);
    if (it != cmt_clk_in_cache.end())
        return it->second;
    WireId res = WireId();
    WireId w = ctx->getBelPinWire(bel, pin);
    if (w != WireId()) {
        pool<WireId> seen{w};
        std::vector<WireId> fr{w};
        for (int d = 0; d < 4 && res == WireId(); d++) {
            std::vector<WireId> nxt;
            for (WireId cur : fr) {
                std::string wn = ctx->nameOfWire(cur);
                if (wn.find("CLK_BUFGCE_") != std::string::npos && wn.find("_CLK_IN") != std::string::npos) {
                    res = cur;
                    break;
                }
                for (PipId p : ctx->getPipsUphill(cur)) {
                    WireId s = ctx->getPipSrcWire(p);
                    if (seen.insert(s).second)
                        nxt.push_back(s);
                }
            }
            fr = std::move(nxt);
        }
    }
    cmt_clk_in_cache[key] = res;
    return res;
}

bool XilinxImpl::cmt_clk_in_conflict(BelId bel) const
{
    if (bel_tile_type(bel).str(ctx) != "CMT_L")
        return false;
    CellInfo *ci = ctx->getBoundBelCell(bel);
    if (ci == nullptr || !ci->type.in(id_BUFCE_BUFCE, id_BUFGCTRL))
        return false;
    std::pair<WireId, NetInfo *> need[2];
    int nneed = 0;
    if (ci->type == id_BUFCE_BUFCE) {
        NetInfo *pn = ci->getPort(id_I);
        if (pn != nullptr) {
            WireId w = cmt_shared_clk_in(bel, id_I);
            if (w != WireId())
                need[nneed++] = {w, pn};
        }
    } else {
        for (IdString p : {id_I0, id_I1}) {
            NetInfo *pn = ci->getPort(p);
            if (pn != nullptr) {
                WireId w = cmt_shared_clk_in(bel, p);
                if (w != WireId())
                    need[nneed++] = {w, pn};
            }
        }
    }
    if (nneed == 0)
        return false;
    Loc cloc = ctx->getBelLocation(bel);
    for (BelId other : ctx->getBelsByTile(cloc.x, cloc.y)) {
        if (other == bel)
            continue;
        CellInfo *oci = ctx->getBoundBelCell(other);
        if (oci == nullptr || !oci->type.in(id_BUFCE_BUFCE, id_BUFGCTRL))
            continue;
        if (oci->type == id_BUFCE_BUFCE) {
            NetInfo *on = oci->getPort(id_I);
            if (on != nullptr) {
                WireId ow = cmt_shared_clk_in(other, id_I);
                for (int i = 0; i < nneed; i++)
                    if (ow == need[i].first && on != need[i].second)
                        return true;
            }
        } else {
            for (IdString op : {id_I0, id_I1}) {
                NetInfo *on = oci->getPort(op);
                if (on != nullptr) {
                    WireId ow = cmt_shared_clk_in(other, op);
                    for (int i = 0; i < nneed; i++)
                        if (ow == need[i].first && on != need[i].second)
                            return true;
                }
            }
        }
    }
    return false;
}

// A BUFGCE or BUFG_GT site drives the clock track its Y names modulo 24
// (BUFGCE_X0Y52 track 4, BUFG_GT_X0Y29 track 5).  A BUFG_GT's track is
// fixed by its site, so a free BUFGCE keeps off the tracks placed ones hold.
static int clock_track(const std::string &site)
{
    const bool drives_a_track = site.rfind("BUFGCE_X", 0) == 0 || site.rfind("BUFG_GT_X", 0) == 0;
    const size_t y = site.rfind('Y');
    return drives_a_track && y != std::string::npos ? std::stoi(site.substr(y + 1)) % 24 : -1;
}

bool XilinxImpl::track_held_by_bufg_gt(BelId bel) const
{
    const int track = clock_track(get_site_name(get_bel_site(bel)).str(ctx));
    if (track < 0)
        return false;
    const IdString bufg_gt = ctx->id("BUFG_GT_BUFG_GT");
    if (bufg_gt_bels_by_track.empty()) {
        bufg_gt_bels_by_track.resize(24);
        for (BelId b : ctx->getBels())
            if (ctx->getBelType(b) == bufg_gt)
                bufg_gt_bels_by_track.at(clock_track(get_site_name(get_bel_site(b)).str(ctx))).push_back(b);
    }
    for (BelId b : bufg_gt_bels_by_track.at(track)) {
        const CellInfo *ci = ctx->getBoundBelCell(b);
        if (ci != nullptr && ci->type == bufg_gt)
            return true;
    }
    return false;
}

bool XilinxImpl::bufce_can_reach_leaf(BelId bel) const
{
    auto it = bufce_reaches_leaf.find(bel);
    if (it != bufce_reaches_leaf.end())
        return it->second;
    WireId in_pin = ctx->getBelPinWire(bel, id_I);
    bool input_reachable = false;
    if (in_pin != WireId()) {
        // Verify at least one expressible uphill pip feeds this BUFGCE's input
        // (some CMT_L BUFGCE sites lack encoded fabric-input mux bits).
        std::queue<WireId> iq;
        pool<WireId> ivis;
        iq.push(in_pin);
        ivis.insert(in_pin);
        while (!iq.empty() && ivis.size() < 64 && !input_reachable) {
            WireId curr = iq.front();
            iq.pop();
            for (auto pip : ctx->getPipsUphill(curr)) {
                if (is_pip_unavail(pip))
                    continue;
                WireId src = ctx->getPipSrcWire(pip);
                if (ctx->getWireType(src).in(id_NODE_PINFEED, id_NODE_PINBOUNCE, id_NODE_LOCAL, id_NODE_SINGLE,
                                             id_NODE_DOUBLE, id_NODE_HQUAD, id_NODE_VQUAD, id_NODE_HLONG, id_NODE_VLONG)) {
                    input_reachable = true;
                    break;
                }
                if (!ivis.count(src)) {
                    ivis.insert(src);
                    iq.push(src);
                }
            }
        }
    }
    WireId start = ctx->getBelPinWire(bel, id_O);
    bool found = false;
    if (input_reachable && start != WireId()) {
        std::queue<WireId> q;
        pool<WireId> visited;
        q.push(start);
        visited.insert(start);
        while (!q.empty() && visited.size() < 4000) {
            WireId curr = q.front();
            q.pop();
            // The first track that feeds leaves decides: every leaf it feeds
            // must be expressible, or the sinks of some leaves cannot be reached.
            if (ctx->getWireName(curr).str(ctx).find("CLK_HDISTR") != std::string::npos) {
                int leaves = 0, expressible = 0;
                for (auto pip : ctx->getPipsDownhill(curr)) {
                    const std::string dn = ctx->getWireName(ctx->getPipDstWire(pip)).str(ctx);
                    if (dn.find("CLK_LEAF_SITES_") == std::string::npos || dn.find("_CLK_IN") == std::string::npos)
                        continue;
                    ++leaves;
                    expressible += is_pip_unavail(pip) ? 0 : 1;
                }
                if (leaves > 0) {
                    found = expressible == leaves;
                    break;
                }
            }
            for (auto pip : ctx->getPipsDownhill(curr)) {
                if (is_pip_unavail(pip))
                    continue;
                WireId dst = ctx->getPipDstWire(pip);
                if (visited.count(dst))
                    continue;
                IdString intent = ctx->getWireType(dst);
                if (intent.in(id_NODE_DOUBLE, id_NODE_HLONG, id_NODE_HQUAD, id_NODE_VLONG, id_NODE_VQUAD,
                              id_NODE_SINGLE, id_NODE_CLE_OUTPUT, id_NODE_OPTDELAY, id_BENTQUAD, id_DOUBLE,
                              id_HLONG, id_HQUAD, id_OPTDELAY, id_SINGLE, id_VLONG, id_VLONG12, id_VQUAD,
                              id_PINBOUNCE))
                    continue;
                visited.insert(dst);
                q.push(dst);
            }
        }
    }
    bufce_reaches_leaf[bel] = found;
    return found;
}

// The bel a RAMB36E1 cascade continues on from `bel`: the chipdb wires its
// CASCADEOUTA (site wire -> tile wire -> the next BRAM tile's CASCADEINA ->
// site wire) to the CASCADEINA of exactly one other RAMB36, in the BRAM tile
// above; BelId() at the top of a column.
BelId XilinxImpl::bram_cascade_next(BelId bel) const
{
    IdString bel_type = ctx->getBelType(bel);
    IdString cascade_out, cascade_in;
    if (bel_type == id_RAMB36E1_RAMB36E1) {
        cascade_out = ctx->id("CASCADEOUTA");
        cascade_in = ctx->id("CASCADEINA");
    } else if (bel_type == id_RAMB36E2_RAMB36E2 || bel_type == id_FIFO36E2_FIFO36E2) {
        cascade_out = ctx->id("CASDOUTA0");
        cascade_in = ctx->id("CASDINA0");
    } else if (bel_type == ctx->id("BEL_URAM288")) {
        cascade_out = ctx->id("CAS_OUT_EN_A");
        cascade_in = ctx->id("CAS_IN_EN_A");
    } else {
        return BelId();
    }
    std::vector<WireId> frontier{ctx->getBelPinWire(bel, cascade_out)}, next;
    pool<WireId> seen;
    if (frontier[0] != WireId())
        seen.insert(frontier[0]);
    for (int hop = 0; hop < 6; hop++) {
        next.clear();
        for (WireId wire : frontier) {
            if (wire == WireId())
                continue;
            for (PipId pip : ctx->getPipsDownhill(wire)) {
                WireId dst = ctx->getPipDstWire(pip);
                if (seen.insert(dst).second)
                    next.push_back(dst);
            }
        }
        for (WireId wire : next) {
            for (auto bp : ctx->getWireBelPins(wire)) {
                if (bp.pin == cascade_in && bp.bel != bel && ctx->getBelType(bp.bel) == bel_type)
                    return bp.bel;
            }
        }
        frontier.swap(next);
    }
    return BelId();
}

BelId XilinxImpl::carry8_next(BelId bel) const
{
    std::vector<WireId> frontier{ctx->getBelPinWire(bel, id_CO7)}, next;
    for (int hop = 0; hop < 4; hop++) {
        next.clear();
        for (WireId wire : frontier) {
            if (wire == WireId())
                continue;
            for (PipId pip : ctx->getPipsDownhill(wire))
                next.push_back(ctx->getPipDstWire(pip));
        }
        for (WireId wire : next) {
            for (auto bp : ctx->getWireBelPins(wire)) {
                if (bp.pin == id_CIN && bp.bel != bel && ctx->getBelType(bp.bel) == id_CARRY8)
                    return bp.bel;
            }
        }
        frontier.swap(next);
    }
    return BelId();
}

BelId XilinxImpl::dsp48e2_next(BelId alu_bel) const
{
    const IdString id_dsp_alu = ctx->id("DSP_ALU");
    const IdString id_dsp_out = ctx->id("DSP_OUTPUT");
    const IdString id_pcout0 = ctx->id("PCOUT0");
    const IdString id_pcin0 = ctx->id("PCIN0");
    const int site = BelSiteKey::unpack(chip_bel_info(ctx->chip_info, alu_bel).site).site;
    Loc loc = ctx->getBelLocation(alu_bel);
    BelId out_bel;
    for (BelId b : ctx->getBelsByTile(loc.x, loc.y)) {
        if (ctx->getBelType(b) == id_dsp_out &&
            BelSiteKey::unpack(chip_bel_info(ctx->chip_info, b).site).site == site) {
            out_bel = b;
            break;
        }
    }
    if (out_bel == BelId())
        return BelId();
    std::vector<WireId> frontier{ctx->getBelPinWire(out_bel, id_pcout0)}, next;
    pool<WireId> seen;
    if (frontier[0] != WireId())
        seen.insert(frontier[0]);
    for (int hop = 0; hop < 6; hop++) {
        next.clear();
        for (WireId wire : frontier) {
            if (wire == WireId())
                continue;
            for (PipId pip : ctx->getPipsDownhill(wire)) {
                WireId dst = ctx->getPipDstWire(pip);
                if (seen.insert(dst).second)
                    next.push_back(dst);
            }
        }
        for (WireId wire : next) {
            for (auto bp : ctx->getWireBelPins(wire)) {
                if (bp.pin == id_pcin0 && bp.bel != alu_bel && ctx->getBelType(bp.bel) == id_dsp_alu)
                    return bp.bel;
            }
        }
        frontier.swap(next);
    }
    return BelId();
}

bool XilinxImpl::getClusterPlacement(ClusterId cluster, BelId root_bel,
                                     std::vector<std::pair<CellInfo *, BelId>> &placement) const
{
    CellInfo *root = getClusterRootCell(cluster);
    if (root->type == id_IDELAYE3) {
        // DATAOUT to D is a dedicated wire inside the same bit slice; an
        // unconstrained TIME-mode IDELAY can also carry its nibble's BITSLICE_CONTROL.
        if (!ctx->isValidBelForCellType(root->type, root_bel))
            return false;
        placement = {{root, root_bel}};
        for (auto *child : root->constr_children) {
            if (child->type == id_ISERDESE3) {
                BelId rx = get_site_bel(get_bel_site(root_bel), ctx->id("ISERDES"));
                if (rx == BelId() || !ctx->isValidBelForCellType(id_ISERDESE3, rx))
                    return false;
                placement.emplace_back(child, rx);
            } else if (child->type == id_BITSLICE_CONTROL_BEL) {
                auto sname = get_site_name(get_bel_site(root_bel)).str(ctx);
                int y = std::stoi(sname.substr(sname.rfind('Y') + 1));
                std::string ctrl_site =
                        "BITSLICE_CONTROL_X0Y" + std::to_string(2 * (y / 13) + ((y % 13) >= 6 ? 1 : 0));
                Loc loc = ctx->getBelLocation(root_bel);
                BelId ctrl = BelId();
                for (BelId b : ctx->getBelsByTile(loc.x, loc.y)) {
                    if (ctx->getBelType(b) == id_BITSLICE_CONTROL_BEL &&
                        get_site_name(get_bel_site(b)).str(ctx) == ctrl_site) {
                        ctrl = b;
                        break;
                    }
                }
                if (ctrl == BelId())
                    return false;
                placement.emplace_back(child, ctrl);
            } else {
                return false;
            }
        }
        return true;
    }
    if (root->type == id_CARRY8) {
        if (!ctx->isValidBelForCellType(root->type, root_bel))
            return false;
        int max_step = 0;
        for (CellInfo *child : root->constr_children)
            max_step = std::max(max_step, -child->constr_y);
        std::vector<BelId> chain(max_step + 1);
        chain[0] = root_bel;
        for (int s = 1; s <= max_step; s++) {
            chain[s] = carry8_next(chain[s - 1]);
            if (chain[s] == BelId())
                return false;
        }
        placement.clear();
        placement.emplace_back(root, root_bel);
        for (CellInfo *child : root->constr_children) {
            int step = -child->constr_y;
            if (step < 0 || step > max_step)
                return false;
            Loc step_loc = ctx->getBelLocation(chain[step]);
            Loc child_loc(step_loc.x + child->constr_x, step_loc.y,
                          child->constr_abs_z ? child->constr_z : step_loc.z + child->constr_z);
            BelId child_bel = ctx->getBelByLocation(child_loc);
            if (child_bel == BelId() || !ctx->isValidBelForCellType(child->type, child_bel))
                return false;
            placement.emplace_back(child, child_bel);
        }
        return true;
    }
    if (root->type == ctx->id("DSP_ALU")) {
        if (!ctx->isValidBelForCellType(root->type, root_bel))
            return false;
        int max_step = 0;
        for (CellInfo *child : root->constr_children)
            max_step = std::max(max_step, -child->constr_y);
        std::vector<BelId> chain(max_step + 1);
        chain[0] = root_bel;
        for (int s = 1; s <= max_step; s++) {
            chain[s] = dsp48e2_next(chain[s - 1]);
            if (chain[s] == BelId())
                return false;
        }
        placement.clear();
        placement.emplace_back(root, root_bel);
        for (CellInfo *child : root->constr_children) {
            int step = -child->constr_y;
            if (step < 0 || step > max_step)
                return false;
            BelId step_alu = chain[step];
            const int step_site = BelSiteKey::unpack(chip_bel_info(ctx->chip_info, step_alu).site).site;
            Loc step_loc = ctx->getBelLocation(step_alu);
            BelId found;
            for (BelId b : ctx->getBelsByTile(step_loc.x, step_loc.y)) {
                if (ctx->getBelType(b) == child->type &&
                    BelSiteKey::unpack(chip_bel_info(ctx->chip_info, b).site).site == step_site) {
                    found = b;
                    break;
                }
            }
            if (found == BelId())
                return false;
            placement.emplace_back(child, found);
        }
        return true;
    }
    const bool is_a_bram_cascade =
            root->type.in(id_RAMB36E1_RAMB36E1, id_RAMB36E2_RAMB36E2, id_FIFO36E2_FIFO36E2, ctx->id("BEL_URAM288"));
    if (!is_a_bram_cascade)
        return HimbaechelAPI::getClusterPlacement(cluster, root_bel, placement);
    const bool root_bel_fits = ctx->isValidBelForCellType(root->type, root_bel);
    if (!root_bel_fits)
        return false;
    placement.clear();
    placement.emplace_back(root, root_bel);
    BelId bel = root_bel;
    for (CellInfo *child : root->constr_children) {
        bel = bram_cascade_next(bel);
        const bool the_column_continues = bel != BelId();
        if (!the_column_continues)
            return false;
        placement.emplace_back(child, bel);
    }
    return true;
}

// constr_y of a cascade or CARRY8 block is only an estimate (rows skip
// clock-region / RCLK / RBRK / BRKH rows).  Once the root is placed, the
// offset is the real one along the chipdb wires.
Loc XilinxImpl::getClusterOffset(const CellInfo *cell) const
{
    CellInfo *root = getClusterRootCell(cell->cluster);
    if (root->type == id_CARRY8 && root != cell && root->bel != BelId()) {
        Loc root_loc = ctx->getBelLocation(root->bel);
        int step = -cell->constr_y;
        BelId bel = root->bel;
        for (int s = 0; s < step && bel != BelId(); s++)
            bel = carry8_next(bel);
        if (bel != BelId()) {
            Loc loc = ctx->getBelLocation(bel);
            return Loc(loc.x - root_loc.x + cell->constr_x, loc.y - root_loc.y,
                       cell->constr_abs_z ? cell->constr_z - root_loc.z : cell->constr_z);
        }
        return HimbaechelAPI::getClusterOffset(cell);
    }
    if (root->type == ctx->id("DSP_ALU") && root != cell && root->bel != BelId()) {
        Loc root_loc = ctx->getBelLocation(root->bel);
        int step = -cell->constr_y;
        BelId step_alu = root->bel;
        for (int s = 0; s < step && step_alu != BelId(); s++)
            step_alu = dsp48e2_next(step_alu);
        if (step_alu != BelId()) {
            const int step_site = BelSiteKey::unpack(chip_bel_info(ctx->chip_info, step_alu).site).site;
            Loc step_loc = ctx->getBelLocation(step_alu);
            for (BelId b : ctx->getBelsByTile(step_loc.x, step_loc.y)) {
                if (ctx->getBelType(b) == cell->type &&
                    BelSiteKey::unpack(chip_bel_info(ctx->chip_info, b).site).site == step_site) {
                    Loc loc = ctx->getBelLocation(b);
                    return Loc(loc.x - root_loc.x, loc.y - root_loc.y, loc.z - root_loc.z);
                }
            }
        }
        return HimbaechelAPI::getClusterOffset(cell);
    }
    const bool in_a_bram_cascade =
            root->type.in(id_RAMB36E1_RAMB36E1, id_RAMB36E2_RAMB36E2, id_FIFO36E2_FIFO36E2, ctx->id("BEL_URAM288")) &&
            root != cell;
    const bool root_is_placed = root->bel != BelId();
    const bool offset_follows_the_chipdb = in_a_bram_cascade && root_is_placed;
    if (!offset_follows_the_chipdb)
        return HimbaechelAPI::getClusterOffset(cell);
    Loc root_loc = ctx->getBelLocation(root->bel);
    BelId bel = root->bel;
    for (CellInfo *child : root->constr_children) {
        bel = bram_cascade_next(bel);
        const bool the_column_ends = bel == BelId();
        if (the_column_ends)
            break;
        const bool reached_this_block = child == cell;
        if (reached_this_block) {
            Loc loc = ctx->getBelLocation(bel);
            return Loc(loc.x - root_loc.x, loc.y - root_loc.y, 0);
        }
    }
    return HimbaechelAPI::getClusterOffset(cell);
}

void XilinxImpl::fixup_placement()
{
    log_info("Running post-placement legalisation...\n");
    for (auto &ts : tile_status) {
        if (!ts.lts)
            continue;
        auto &lt = *(ts.lts);
        for (int z = 0; z < 8; z++) {
            // Fixup LUT connectivity - applies whenever a LUT5 is used
            CellInfo *lut5 = lt.cells[z << 4 | BEL_5LUT];
            if (!lut5)
                continue;
            auto l5_tags = get_tags(lut5);
            dict<IdString, std::vector<int>> lut5Inputs, lut6Inputs;
            for (int i = 0; i < l5_tags->lut.input_count; i++)
                if (l5_tags->lut.input_sigs[i])
                    lut5Inputs[l5_tags->lut.input_sigs[i]->name].push_back(i);
            CellInfo *lut6 = lt.cells[z << 4 | BEL_6LUT];
            if (lut6) {
                auto l6_tags = get_tags(lut6);
                for (int i = 0; i < l6_tags->lut.input_count; i++)
                    if (l6_tags->lut.input_sigs[i])
                        lut6Inputs[l6_tags->lut.input_sigs[i]->name].push_back(i);
            }
            if (l5_tags->lut.is_memory || l5_tags->lut.is_srl) {
                if (lut6) {
                    if (!lut6->ports.count(id_A6)) {
                        lut6->addInput(id_A6);
                    }
                    lut6->connectPort(id_A6, ctx->nets.at(ctx->id("$PACKER_VCC_NET")).get());
                }
                continue;
            }
            std::set<IdString> uniqueInputs;
            for (auto i5 : lut5Inputs)
                uniqueInputs.insert(i5.first);
            for (auto i6 : lut6Inputs)
                uniqueInputs.insert(i6.first);
            // Disconnect LUT inputs, and re-connect them to not overlap
            IdString ports[6] = {id_A1, id_A2, id_A3, id_A4, id_A5, id_A6};
            for (auto p : ports) {
                lut5->disconnectPort(p);
                lut5->attrs.erase(ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx)));
                if (lut6) {
                    lut6->attrs.erase(ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx)));
                    lut6->disconnectPort(p);
                }
            }
            int index = 0;
            for (auto i : uniqueInputs) {
                if (lut5Inputs.count(i)) {
                    if (!lut5->ports.count(ports[index])) {
                        lut5->ports[ports[index]].name = ports[index];
                        lut5->ports[ports[index]].type = PORT_IN;
                    }
                    lut5->connectPort(ports[index], ctx->nets.at(i).get());
                    lut5->attrs[ctx->idf("X_ORIG_PORT_%s", ports[index].c_str(ctx))] = std::string("");
                    bool first = true;
                    for (auto inp : lut5Inputs[i]) {
                        lut5->attrs[ctx->idf("X_ORIG_PORT_%s", ports[index].c_str(ctx))].str +=
                                (first ? "I" : " I") + std::to_string(inp);
                        first = false;
                    }
                }
                if (lut6 && lut6Inputs.count(i)) {
                    if (!lut6->ports.count(ports[index])) {
                        lut6->ports[ports[index]].name = ports[index];
                        lut6->ports[ports[index]].type = PORT_IN;
                    }
                    lut6->connectPort(ports[index], ctx->nets.at(i).get());

                    lut6->attrs[ctx->idf("X_ORIG_PORT_%s", ports[index].c_str(ctx))] = std::string("");
                    bool first = true;
                    for (auto inp : lut6Inputs[i]) {
                        lut6->attrs[ctx->idf("X_ORIG_PORT_%s", ports[index].c_str(ctx))].str +=
                                (first ? "I" : " I") + std::to_string(inp);
                        first = false;
                    }
                }
                ++index;
            }
            lut5->renamePort(id_O6, id_O5);
            lut5->attrs.erase(id_X_ORIG_PORT_O6);
            lut5->attrs[id_X_ORIG_PORT_O5] = std::string("O");

            if (lut6) {
                if (!lut6->ports.count(id_A6)) {
                    lut6->addInput(id_A6);
                }
                lut6->connectPort(id_A6, ctx->nets.at(ctx->id("$PACKER_VCC_NET")).get());
            }
        }
    }
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_PS7_PS7) {
            log_info("Tieing unused PS7 inputs to constants...\n");
            for (IdString pname : ctx->getBelPins(ci->bel)) {
                if (ci->ports.count(pname) && ci->ports.at(pname).net != nullptr &&
                    ci->ports.at(pname).net->driver.cell != nullptr)
                    continue;
                if (ctx->getBelPinType(ci->bel, pname) != PORT_IN)
                    continue;
                std::string name = pname.str(ctx);
                if (name.find("_PAD_") != std::string::npos)
                    continue;
                if (boost::starts_with(name, "TEST") || boost::starts_with(name, "DEBUGSELECT") ||
                    boost::starts_with(name, "MIO") || boost::starts_with(name, "DDR"))
                    continue;
                bool constval = false;
                ci->ports[pname].name = pname;
                ci->ports[pname].type = PORT_IN;
                if (ci->ports[pname].net != nullptr) {
                    ci->disconnectPort(pname);
                    ci->attrs.erase(ctx->idf("X_ORIG_PORT_", name.c_str()));
                }
                ci->connectPort(pname,
                                ctx->nets.at(constval ? ctx->id("$PACKER_VCC_NET") : ctx->id("$PACKER_GND_NET")).get());
            }
        }
    }
}

void XilinxImpl::fixup_routing()
{
    log_info("Running post-routing legalisation...\n");
    /*
     * Convert LUT permutation into correct physical connections (i.e. effectively eliminating the permutation pips),
     * then specifying the permutation as a new physical-to-logical mapping using X_ORIG_PORT. This keeps RapidWright
     * and Vivado happy, preserving the original logical netlist
     */
    dict<int, std::vector<int>> used_perm_pips; // tile -> [extra_data] for LUT perm pips

    for (auto &net : ctx->nets) {
        NetInfo *ni = net.second.get();
        for (auto &wire : ni->wires) {
            PipId pip = wire.second.pip;
            if (pip == PipId())
                continue;
            auto &pd = chip_pip_info(ctx->chip_info, pip);
            if (pd.flags != PIP_LUT_PERMUTATION)
                continue;
            const auto &extra_data = *reinterpret_cast<const XlnxPipExtraDataPOD *>(pd.extra_data.get());
            used_perm_pips[pip.tile].push_back(extra_data.pip_config);
        }
    }

    for (size_t ti = 0; ti < tile_status.size(); ti++) {
        if (!used_perm_pips.count(int(ti)))
            continue;
        auto &ts = tile_status.at(ti);
        if (!ts.lts)
            continue;

        auto &lt = *ts.lts;
        for (int z = 0; z < 8; z++) {
            CellInfo *lut5 = lt.cells[z << 4 | BEL_5LUT];
            CellInfo *lut6 = lt.cells[z << 4 | BEL_6LUT];
            if (lut5 == nullptr && lut6 == nullptr)
                continue;
            auto &pp = used_perm_pips.at(ti);
            // from -> to
            dict<IdString, std::vector<IdString>> new_connections;
            IdString ports[6] = {id_A1, id_A2, id_A3, id_A4, id_A5, id_A6};
            for (auto pip : pp) {
                if (((pip >> 8) & 0xF) != z)
                    continue;
                new_connections[ports[(pip >> 4) & 0xF]].push_back(ports[pip & 0xF]);
            }
            dict<IdString, NetInfo *> orig_nets;
            dict<IdString, std::string> orig_ports_l6, orig_ports_l5;
            for (int i = 0; i < 6; i++) {
                NetInfo *l6net = lut6 ? lut6->getPort(ports[i]) : nullptr;
                NetInfo *l5net = lut5 ? lut5->getPort(ports[i]) : nullptr;
                orig_nets[ports[i]] = (l6net ? l6net : l5net);
                if (lut6)
                    orig_ports_l6[ports[i]] =
                            str_or_default(lut6->attrs, ctx->idf("X_ORIG_PORT_%s", ports[i].c_str(ctx)));
                if (lut5)
                    orig_ports_l5[ports[i]] =
                            str_or_default(lut5->attrs, ctx->idf("X_ORIG_PORT_%s", ports[i].c_str(ctx)));
            }
            for (auto &nc : new_connections) {
                if (lut6)
                    lut6->disconnectPort(nc.first);
                if (lut5)
                    lut5->disconnectPort(nc.first);
                for (auto &dst : nc.second) {
                    if (lut6)
                        lut6->disconnectPort(dst);
                    if (lut5)
                        lut5->disconnectPort(dst);
                }
            }
            for (int i = 0; i < 6; i++) {
                if (lut6)
                    lut6->attrs.erase(ctx->idf("X_ORIG_PORT_%s", ports[i].c_str(ctx)));
                if (lut5)
                    lut5->attrs.erase(ctx->idf("X_ORIG_PORT_%s", ports[i].c_str(ctx)));
            }
            for (int i = 0; i < 6; i++) {
                auto p = ports[i];
                if (!new_connections.count(p) || new_connections.at(p).empty())
                    continue;
                if (lut6) {
                    if (!lut6->ports.count(p)) {
                        lut6->addInput(p);
                    }
                    lut6->connectPort(p, orig_nets[new_connections.at(p).front()]);
                    lut6->attrs[ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx))] = std::string("");
                    auto &orig_attr = lut6->attrs[ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx))].str;
                    bool first = true;
                    for (auto &nc : new_connections.at(p)) {
                        const std::string separator = first ? "" : " ";
                        orig_attr += separator + orig_ports_l6[nc];
                        first = false;
                    }
                    if (orig_attr.empty())
                        lut6->attrs.erase(ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx)));
                }
                if (lut5) {
                    if (!lut5->ports.count(p)) {
                        lut5->addInput(p);
                    }
                    lut5->connectPort(p, orig_nets[new_connections.at(p).front()]);
                    lut5->attrs[ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx))] = std::string("");
                    auto &orig_attr = lut5->attrs[ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx))].str;
                    bool first = true;
                    for (auto &nc : new_connections.at(p)) {
                        const std::string separator = first ? "" : " ";
                        orig_attr += separator + orig_ports_l5[nc];
                        first = false;
                    }
                    if (orig_attr.empty())
                        lut5->attrs.erase(ctx->idf("X_ORIG_PORT_%s", p.c_str(ctx)));
                }
            }
        }
    }

    /*
     * Keep each net's route consistent with the remapping above. A used permutation pip runs from physical pin j's tile wire
     * to logical pin i's site wire; the LUT port is now physical pin j, so the route must end at j's site wire, or
     * Context::getNetinfoRouteDelay cannot walk from the sink back to the source and STA and the SDF fall back to
     * predictArcDelay (an estimate) for every permuted LUT input. Replace each non-identity permutation pip with the identity
     * pip from the same tile wire: same physical pin, so the same timing class, and FASM writes no permutation pips.
     * Unbind all first: two nets can swap pins, and each new end is the other's old one.
     */
    {
        std::vector<std::pair<NetInfo *, std::pair<PipId, PlaceStrength>>> swaps;
        for (auto &net : ctx->nets) {
            NetInfo *ni = net.second.get();
            for (auto &wire : ni->wires) {
                PipId pip = wire.second.pip;
                const bool no_pip = pip == PipId();
                if (no_pip)
                    continue;
                auto &pd = chip_pip_info(ctx->chip_info, pip);
                const bool not_permutation = pd.flags != PIP_LUT_PERMUTATION;
                if (not_permutation)
                    continue;
                int cfg = reinterpret_cast<const XlnxPipExtraDataPOD *>(pd.extra_data.get())->pip_config;
                const bool already_identity = ((cfg >> 4) & 0xF) == (cfg & 0xF);
                if (already_identity)
                    continue;
                swaps.push_back({ni, {pip, wire.second.strength}});
            }
        }
        int unmatched = 0;
        struct Rebind
        {
            NetInfo *net;
            PipId old_pip, new_pip;
            PlaceStrength strength;
        };
        std::vector<Rebind> binds;
        for (auto &s : swaps) {
            PipId pip = s.second.first;
            int cfg = reinterpret_cast<const XlnxPipExtraDataPOD *>(chip_pip_info(ctx->chip_info, pip).extra_data.get())
                              ->pip_config;
            PipId ident;
            for (PipId p : ctx->getPipsDownhill(ctx->getPipSrcWire(pip))) {
                auto &qd = chip_pip_info(ctx->chip_info, p);
                const bool not_permutation = qd.flags != PIP_LUT_PERMUTATION;
                if (not_permutation)
                    continue;
                int qc = reinterpret_cast<const XlnxPipExtraDataPOD *>(qd.extra_data.get())->pip_config;
                const bool is_identity_of_same_pin = (qc >> 8) == (cfg >> 8) &&
                                                     ((qc >> 4) & 0xF) == ((cfg >> 4) & 0xF) &&
                                                     (qc & 0xF) == ((cfg >> 4) & 0xF);
                if (is_identity_of_same_pin) {
                    ident = p;
                    break;
                }
            }
            const bool no_identity = ident == PipId();
            if (no_identity) {
                unmatched++;
                continue;
            }
            binds.push_back({s.first, pip, ident, s.second.second});
        }
        for (auto &b : binds) // all old ends free before any new one is taken
            ctx->unbindPip(b.old_pip);
        // One physical pin can feed several logical pins of the same LUTs (a net on two inputs): its permutation pips then share
        // one identity pip, which the net may also hold already (one of the logical pins was the physical one). Bind it once.
        int shared = 0, conflict = 0;
        for (auto &b : binds) {
            NetInfo *pn = ctx->getBoundPipNet(b.new_pip);
            const bool net_holds_it_already = pn == b.net;
            if (net_holds_it_already) {
                shared++;
                continue;
            }
            NetInfo *wn = ctx->getBoundWireNet(ctx->getPipDstWire(b.new_pip));
            const bool held_by_another_net = pn != nullptr || wn != nullptr;
            if (held_by_another_net) {
                conflict++;
                log_warning("permuted LUT input of net '%s': identity pip %s is held by net '%s', not re-bound\n",
                            b.net->name.c_str(ctx), ctx->nameOfPip(b.new_pip), (pn ? pn : wn)->name.c_str(ctx));
                // The old pip was unbound above; put it back so the input keeps a route (timed as an estimate, as
                // before this block), unless an identity pip bound earlier in this loop took its wire.
                const bool old_end_is_free = ctx->getBoundPipNet(b.old_pip) == nullptr &&
                                             ctx->getBoundWireNet(ctx->getPipDstWire(b.old_pip)) == nullptr;
                if (old_end_is_free)
                    ctx->bindPip(b.old_pip, b.net, b.strength);
                continue;
            }
            ctx->bindPip(b.new_pip, b.net, b.strength);
        }
        // Every swapped input was moved to its physical pin above, re-bound or not, so the timing is analysed again
        // after this whenever there was one: an input left on its old pip is timed as an estimate from here on.
        lut_perm_remapped = int(swaps.size());
        log_info("    %d permuted LUT inputs re-bound to the identity pip of their physical pin (%d without one, %d sharing "
                 "one, %d held by another net)\n",
                 int(binds.size()), unmatched, shared, conflict);
    }

    /*
     * Legalise route through OSERDESE3s
     */
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_OSERDESE3 && !boost::starts_with(ctx->args.device, "xcku")) {
            if (ci->getPort(id_T_OUT) != nullptr)
                continue;
            ci->params[id_OSERDES_T_BYPASS] = std::string("TRUE");
        }
    }
}

NEXTPNR_NAMESPACE_END
