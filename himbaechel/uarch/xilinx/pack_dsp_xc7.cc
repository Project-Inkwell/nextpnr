/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2020  Myrtle Shah <gatecat@ds0.me>
 *  Copyright (C) 2023  Hans Baier <hansfbaier@gmail.com>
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
#include "pack.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

static bool is_cascade_input(const PortInfo &port, const Context *ctx)
{
    if (port.name == id_CARRYCASCIN || port.name == id_MULTSIGNIN)
        return true;
    const std::string &str = port.name.c_str(ctx);
    return boost::starts_with(str, "ACIN") || boost::starts_with(str, "BCIN") || boost::starts_with(str, "PCIN");
}
static bool is_cascade_output(const PortInfo &port, const Context *ctx)
{
    if (port.name == id_CARRYCASCOUT || port.name == id_MULTSIGNOUT)
        return true;
    const std::string &str = port.name.c_str(ctx);
    return boost::starts_with(str, "ACOUT") || boost::starts_with(str, "BCOUT") || boost::starts_with(str, "PCOUT");
}

// Return : the number of DSP marked as cascaded
unsigned XC7Packer::walk_dsp(CellInfo *root, CellInfo *current_cell, int constr_z)
{
    CellInfo *cascaded_cell = nullptr;
    unsigned num_casc = 0;

    auto check_illegal_fanout = [&](NetInfo *ni, std::string port) {
        if (ni->users.entries() > 1)
            log_error("Port %s connected to net %s has more than one user\n", port.c_str(), ni->name.c_str(ctx));

        PortRef &user = *ni->users.begin();
        if (user.cell->type != id_DSP48E1_DSP48E1)
            log_error("User %s of net %s is not a DSP block, but %s\n", user.cell->name.c_str(ctx), ni->name.c_str(ctx),
                      user.cell->type.c_str(ctx));
    };

    // see if any cascade outputs are connected
    for (auto port : current_cell->ports) {
        if (!is_cascade_output(port.second, ctx))
            continue;
        NetInfo *cout_net = port.second.net;

        if (cout_net == nullptr || cout_net->users.empty())
            continue;

        check_illegal_fanout(cout_net, port.first.c_str(ctx));
        PortRef &user = *cout_net->users.begin();
        CellInfo *cout_cell = user.cell;
        NPNR_ASSERT(cout_cell != nullptr);

        if (cascaded_cell != nullptr && cout_cell != cascaded_cell)
            log_error("the cascading outputs of DSP block %s are connected to different cells\n",
                      current_cell->name.c_str(ctx));

        cascaded_cell = cout_cell;
    }

    if (cascaded_cell != nullptr) {
        auto is_lower_bel = constr_z == BEL_LOWER_DSP;

        cascaded_cell->cluster = root->name;
        root->constr_children.push_back(cascaded_cell);
        cascaded_cell->constr_x = 0;
        // The connected cell has to be above the current cell,
        // otherwise it cannot be routed, because the cascading ports
        // are only connected to the DSP above
        auto previous_y = (current_cell == root) ? 0 : current_cell->constr_y;
        cascaded_cell->constr_y = previous_y + (is_lower_bel ? -5 : 0);
        cascaded_cell->constr_z = constr_z;
        cascaded_cell->constr_abs_z = true;

        num_casc += 1;
        num_casc += walk_dsp(root, cascaded_cell, is_lower_bel ? BEL_UPPER_DSP : BEL_LOWER_DSP);
    }

    return num_casc;
}

void XC7Packer::pack_dsps()
{
    log_info("Packing DSPs..\n");

    if (boost::starts_with(ctx->args.device, "xcku")) {
        const IdString id_dsp48e2 = ctx->id("DSP48E2");
        std::vector<CellInfo *> dsps;
        for (auto &cell : ctx->cells)
            if (cell.second->type == id_dsp48e2)
                dsps.push_back(cell.second.get());
        if (dsps.empty())
            return;

        auto is_const = [&](NetInfo *n) {
            return n == nullptr || n->driver.cell == nullptr ||
                   n->driver.cell->type.in(id_GND, id_VCC, id_PSEUDO_GND, id_PSEUDO_VCC);
        };
        auto wire_bus = [&](const std::string &base, CellInfo *src, const std::string &sp, CellInfo *dst,
                            const std::string &dp, int count, CellInfo *dst2 = nullptr, const std::string &dp2 = "") {
            for (int i = 0; i < count; i++) {
                std::string sname = count == 1 ? sp : (sp + std::to_string(i));
                std::string dname = count == 1 ? dp : (dp + std::to_string(i));
                NetInfo *net = ctx->createNet(ctx->id(base + "$" + sname));
                IdString sid = ctx->id(sname), did = ctx->id(dname);
                src->addOutput(sid);
                src->connectPort(sid, net);
                dst->addInput(did);
                dst->connectPort(did, net);
                if (dst2 != nullptr) {
                    IdString d2id = ctx->id(count == 1 ? dp2 : (dp2 + std::to_string(i)));
                    dst2->addInput(d2id);
                    dst2->connectPort(d2id, net);
                }
            }
        };

        struct PackedDsp {
            CellInfo *alu, *ab, *out;
            std::vector<CellInfo *> sub;
        };
        std::vector<PackedDsp> packed_dsps;
        dict<IdString, int> sub_to_dsp;
        for (CellInfo *ci : dsps) {
            const std::string pfx = ci->name.str(ctx);
            auto mk = [&](const char *sub) {
                CellInfo *c = ctx->createCell(ctx->id(pfx + "$" + sub), ctx->id(sub));
                return c;
            };
            CellInfo *alu = mk("DSP_ALU");
            CellInfo *ab = mk("DSP_A_B_DATA");
            CellInfo *cdata = mk("DSP_C_DATA");
            CellInfo *pdata = mk("DSP_PREADD_DATA");
            CellInfo *preadd = mk("DSP_PREADD");
            CellInfo *mult = mk("DSP_MULTIPLIER");
            CellInfo *mdata = mk("DSP_M_DATA");
            CellInfo *out = mk("DSP_OUTPUT");

            alu->params = ci->params;
            if (ci->attrs.count(id_LOC))
                alu->attrs[id_LOC] = ci->attrs.at(id_LOC);
            alu->cluster = alu->name;
            for (CellInfo *child : {ab, cdata, pdata, preadd, mult, mdata, out}) {
                child->cluster = alu->name;
                child->constr_x = 0;
                child->constr_y = 0;
                alu->constr_children.push_back(child);
            }

            const bool a_casc = str_or_default(ci->params, ctx->id("A_INPUT"), "DIRECT") == "CASCADE";
            const bool b_casc = str_or_default(ci->params, ctx->id("B_INPUT"), "DIRECT") == "CASCADE";

            auto route_port = [&](const std::string &orig, NetInfo *net, PortType dir) {
                if (net == nullptr)
                    return;
                // Strip [k] into k
                std::string flat;
                flat.reserve(orig.size());
                for (char ch : orig)
                    if (ch != '[' && ch != ']')
                        flat.push_back(ch);
                auto attach = [&](CellInfo *c, const std::string &pin) {
                    IdString pid = ctx->id(pin);
                    if (!c->ports.count(pid)) {
                        if (dir == PORT_OUT)
                            c->addOutput(pid);
                        else
                            c->addInput(pid);
                    }
                    c->connectPort(pid, net);
                };
                if (flat == "CLK") {
                    for (CellInfo *c : {alu, ab, cdata, pdata, mdata, out})
                        attach(c, "CLK");
                } else if (flat == "CEM") {
                    attach(alu, "CEM");
                    attach(mdata, "CEM");
                } else if (boost::starts_with(flat, "ACIN")) {
                    if (a_casc || !is_const(net))
                        attach(ab, flat);
                } else if (boost::starts_with(flat, "BCIN")) {
                    if (b_casc || !is_const(net))
                        attach(ab, flat);
                } else if (boost::starts_with(flat, "PCIN") || flat == "CARRYCASCIN" || flat == "MULTSIGNIN") {
                    if (!is_const(net))
                        attach(alu, flat);
                } else if (boost::starts_with(flat, "ACOUT") || boost::starts_with(flat, "BCOUT") ||
                           flat == "CEA1" || flat == "CEA2" || flat == "CEB1" || flat == "CEB2" ||
                           flat == "RSTA" || flat == "RSTB" ||
                           (flat.size() >= 2 && (flat[0] == 'A' || flat[0] == 'B') && std::isdigit(flat[1]))) {
                    attach(ab, flat);
                } else if (flat == "CEC" || flat == "RSTC" ||
                           (flat.size() >= 2 && flat[0] == 'C' && std::isdigit(flat[1]))) {
                    attach(cdata, flat);
                } else if (flat == "CEAD" || flat == "CED" || flat == "CEINMODE" || flat == "RSTD" ||
                           flat == "RSTINMODE" || boost::starts_with(flat, "INMODE")) {
                    attach(pdata, flat);
                } else if (flat.size() >= 2 && flat[0] == 'D' && std::isdigit(flat[1])) {
                    attach(pdata, "DIN" + flat.substr(1));
                } else if (flat == "RSTM") {
                    attach(mdata, flat);
                } else if (boost::starts_with(flat, "ALUMODE") || boost::starts_with(flat, "OPMODE") ||
                           boost::starts_with(flat, "CARRYINSEL") || flat == "CARRYIN" || flat == "CEALUMODE" ||
                           flat == "CECARRYIN" || flat == "CECTRL" || flat == "RSTALLCARRYIN" ||
                           flat == "RSTALUMODE" || flat == "RSTCTRL") {
                    attach(alu, flat);
                } else if (flat == "PATTERNDETECT") {
                    attach(out, "PATTERN_DETECT");
                } else if (flat == "PATTERNBDETECT") {
                    attach(out, "PATTERN_B_DETECT");
                } else if (flat == "CEP" || flat == "RSTP" || flat == "CARRYCASCOUT" || flat == "MULTSIGNOUT" ||
                           flat == "OVERFLOW" || flat == "UNDERFLOW" || boost::starts_with(flat, "CARRYOUT") ||
                           boost::starts_with(flat, "PCOUT") || boost::starts_with(flat, "XOROUT") ||
                           (flat.size() >= 2 && flat[0] == 'P' && std::isdigit(flat[1]))) {
                    attach(out, flat);
                }
            };

            std::vector<std::tuple<std::string, NetInfo *, PortType>> ports;
            for (auto &p : ci->ports)
                ports.emplace_back(p.first.str(ctx), p.second.net, p.second.type);
            for (auto &p : ports)
                ci->disconnectPort(ctx->id(std::get<0>(p)));
            for (auto &p : ports)
                route_port(std::get<0>(p), std::get<1>(p), std::get<2>(p));

            // Internal hardwired intra-site connections between DSP48E2 sub-BELs.
            wire_bus(pfx, ab, "A_ALU", alu, "A_ALU", 30);
            wire_bus(pfx, ab, "B_ALU", alu, "B_ALU", 18);
            wire_bus(pfx, ab, "A1_DATA", pdata, "A1_DATA", 27);
            wire_bus(pfx, ab, "A2_DATA", pdata, "A2_DATA", 27);
            wire_bus(pfx, ab, "B1_DATA", pdata, "B1_DATA", 18);
            wire_bus(pfx, ab, "B2_DATA", pdata, "B2_DATA", 18);
            wire_bus(pfx, pdata, "A2A1", mult, "A2A1", 27);
            wire_bus(pfx, pdata, "B2B1", mult, "B2B1", 18);
            wire_bus(pfx, pdata, "AD_DATA", mult, "AD_DATA", 27);
            wire_bus(pfx, pdata, "D_DATA", preadd, "D_DATA", 27);
            wire_bus(pfx, pdata, "PREADD_AB", preadd, "PREADD_AB", 27);
            wire_bus(pfx, pdata, "ADDSUB", preadd, "ADDSUB", 1);
            wire_bus(pfx, pdata, "INMODE_2", preadd, "INMODE2", 1);
            wire_bus(pfx, preadd, "AD", pdata, "AD", 27);
            wire_bus(pfx, mult, "U", mdata, "U", 45);
            wire_bus(pfx, mult, "V", mdata, "V", 45);
            wire_bus(pfx, mult, "AMULT26", alu, "AMULT26", 1);
            wire_bus(pfx, mult, "BMULT17", alu, "BMULT17", 1);
            wire_bus(pfx, mdata, "U_DATA", alu, "U_DATA", 45);
            wire_bus(pfx, mdata, "V_DATA", alu, "V_DATA", 45);
            wire_bus(pfx, cdata, "C_DATA", alu, "C_DATA", 48, out, "C_DATA");
            wire_bus(pfx, alu, "ALU_OUT", out, "ALU_OUT", 48);
            wire_bus(pfx, alu, "COUT", out, "COUT", 4);
            wire_bus(pfx, alu, "XOR_MX", out, "XOR_MX", 8);
            wire_bus(pfx, alu, "ALUMODE10", out, "ALUMODE10", 1);
            wire_bus(pfx, alu, "MULTSIGN_ALU", out, "MULTSIGN_ALU", 1);
            if (int_or_default(alu->params, ctx->id("PREG"), 1) != 0) {
                wire_bus(pfx, out, "P_FDBK", alu, "P_FDBK", 48);
                wire_bus(pfx, out, "P_FDBK_47", alu, "P_FDBK_47", 1);
                wire_bus(pfx, out, "CCOUT_FB", alu, "CCOUT", 1);
            }

            int idx = int(packed_dsps.size());
            std::vector<CellInfo *> subs{alu, ab, cdata, pdata, preadd, mult, mdata, out};
            for (CellInfo *s : subs)
                sub_to_dsp[s->name] = idx;
            packed_dsps.push_back({alu, ab, out, subs});
            packed_cells.insert(ci->name);
        }
        // Chain cascaded DSP48E2 blocks (PCOUT->PCIN, ACOUT->ACIN, BCOUT->BCIN,
        // CARRYCASCOUT->CARRYCASCIN) into a single vertical cluster so
        // getClusterPlacement() places them along the dedicated cascade column.
        std::vector<int> prev_dsp(packed_dsps.size(), -1), next_dsp(packed_dsps.size(), -1);
        auto check_casc = [&](int dst_idx, CellInfo *c, const char *in_pin) {
            NetInfo *n = c->getPort(ctx->id(in_pin));
            if (n == nullptr || n->driver.cell == nullptr)
                return;
            auto it = sub_to_dsp.find(n->driver.cell->name);
            if (it == sub_to_dsp.end() || it->second == dst_idx)
                return;
            int src_idx = it->second;
            prev_dsp[dst_idx] = src_idx;
            next_dsp[src_idx] = dst_idx;
        };
        for (int i = 0; i < int(packed_dsps.size()); i++) {
            check_casc(i, packed_dsps[i].alu, "PCIN0");
            check_casc(i, packed_dsps[i].alu, "CARRYCASCIN");
            check_casc(i, packed_dsps[i].ab, "ACIN0");
            check_casc(i, packed_dsps[i].ab, "BCIN0");
        }
        for (int i = 0; i < int(packed_dsps.size()); i++) {
            if (prev_dsp[i] != -1 || next_dsp[i] == -1)
                continue;
            CellInfo *root = packed_dsps[i].alu;
            int cur = next_dsp[i];
            int step = 1;
            while (cur != -1) {
                CellInfo *calu = packed_dsps[cur].alu;
                calu->constr_children.clear();
                for (CellInfo *s : packed_dsps[cur].sub) {
                    s->cluster = root->name;
                    s->constr_x = 0;
                    s->constr_y = -step;
                    root->constr_children.push_back(s);
                }
                cur = next_dsp[cur];
                step++;
            }
            log_info("   Chained %d cascaded DSP48E2 blocks rooted at '%s'.\n", step, root->name.c_str(ctx));
        }
        flush_cells();
        log_info("   Packed %zu DSP48E2 block(s) into sub-BEL clusters.\n", dsps.size());
        return;
    }

    dict<IdString, XFormRule> dsp_rules;
    dsp_rules[id_DSP48E1].new_type = id_DSP48E1_DSP48E1;
    generic_xform(dsp_rules, true);

    std::vector<CellInfo *> all_dsps;

    // Clean connections of DSPs
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();

        auto add_const_pin = [&](PortInfo &port, std::string &pins, std::string &pin_name, std::string net) {
            if (port.net && port.net->name == ctx->id(net)) {
                ci->disconnectPort(port.name);
                pins += " " + pin_name;
            }
        };

        if (ci->type == id_DSP48E1_DSP48E1) {
            all_dsps.push_back(ci);
            auto gnd_attr = ctx->id("DSP_GND_PINS");
            auto vcc_attr = ctx->id("DSP_VCC_PINS");

            auto gnd_pins = str_or_default(ci->attrs, gnd_attr, "");
            auto vcc_pins = str_or_default(ci->attrs, vcc_attr, "");

            for (auto &port : ci->ports) {
                std::string n = port.first.str(ctx);

                // Cascading inputs do not use routing resources, so disconnect them if constants
                if (is_cascade_input(port.second, ctx)) {
                    if (port.second.net == nullptr)
                        continue;
                    if (port.second.net->name == ctx->id("$PACKER_GND_NET"))
                        ci->disconnectPort(port.first);
                }

                // prjxray has extra bits for these ports to hardwire them to VCC/GND
                // as these seem to be interal to the tile,
                // this saves us from having to route those externally.
                // INMODE, ALUMODE2/3 and OPMODE6 have no other way in: the db has
                // them only as these tile bits and in no pip list, so a constant
                // left on them is routed nowhere and the pin takes the tile's
                // default through its inverter -- for an inferred multiply,
                // INMODE[1]=1, which gates the A operand to zero (UG479).
                // fasm.cc chooses each tieoff from the pin's logical value.
                const bool tied_in_tile = boost::starts_with(n, "D") || boost::starts_with(n, "RSTD") ||
                                          boost::starts_with(n, "INMODE") || boost::starts_with(n, "ALUMODE2") ||
                                          boost::starts_with(n, "ALUMODE3") || boost::starts_with(n, "OPMODE6") ||
                                          boost::starts_with(n, "CARRYINSEL2") || boost::starts_with(n, "CED") ||
                                          boost::starts_with(n, "CEAD") || boost::starts_with(n, "CEINMODE") ||
                                          boost::starts_with(n, "CEALUMODE");
                if (tied_in_tile) {
                    add_const_pin(port.second, gnd_pins, n, "$PACKER_GND_NET");
                    add_const_pin(port.second, vcc_pins, n, "$PACKER_VCC_NET");
                }
            }

            ci->attrs[gnd_attr] = gnd_pins;
            ci->attrs[vcc_attr] = vcc_pins;
        }
    }

    // Find the roots of cascaded DSP
    std::vector<CellInfo *> dsp_roots;
    for (auto ci : all_dsps) {
        bool cascade_input_used = false;
        for (auto port : ci->ports) {
            if (!is_cascade_input(port.second, ctx))
                continue;
            if (port.second.net != nullptr) {
                cascade_input_used = true;
                break;
            }
        }

        if (!cascade_input_used) {
            dsp_roots.push_back(ci);
        }
    }

    // Create clusters of cascaded DSPs
    unsigned num_casc = 0;
    for (auto root : dsp_roots) {
        root->constr_abs_z = true;
        root->constr_z = BEL_LOWER_DSP;
        unsigned loc_casc = walk_dsp(root, root, BEL_UPPER_DSP);
        if (loc_casc > 0) {
            root->cluster = root->name;
        }
        num_casc += loc_casc;
    }
    if (num_casc > 0) {
        log_info("Found %u cascaded DSP from %u roots\n", num_casc, (unsigned)dsp_roots.size());
    }
}

NEXTPNR_NAMESPACE_END
