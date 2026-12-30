/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2019-23  Myrtle Shah <gatecat@ds0.me>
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

#include <algorithm>
#include <boost/algorithm/string.hpp>
#include <cmath>
#include <queue>
#include <unordered_set>
#include "design_utils.h"
#include "extra_data.h"
#include "log.h"
#include "nextpnr.h"
#include "pack.h"
#include "pins.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

CellInfo *XilinxPacker::insert_obuf(IdString name, IdString type, NetInfo *i, NetInfo *o, NetInfo *tri)
{
    auto obuf = create_cell(type, name);
    obuf->connectPort(id_I, i);
    obuf->connectPort(id_T, tri);
    obuf->connectPort(id_O, o);
    return obuf;
}

CellInfo *XilinxPacker::insert_outinv(IdString name, NetInfo *i, NetInfo *o)
{
    auto inv = create_cell(id_INV, name);
    inv->connectPort(id_I, i);
    inv->connectPort(id_O, o);
    return inv;
}

CellInfo *XC7Packer::insert_ibuf(IdString name, IdString type, NetInfo *i, NetInfo *o)
{
    auto inbuf = create_cell(type, name);
    inbuf->connectPort(id_I, i);
    inbuf->connectPort(id_O, o);
    return inbuf;
}

CellInfo *XC7Packer::insert_diffibuf(IdString name, IdString type, const std::array<NetInfo *, 2> &i, NetInfo *o)
{
    auto inbuf = create_cell(type, name);
    inbuf->connectPort(id_I, i[0]);
    inbuf->connectPort(id_IB, i[1]);
    inbuf->connectPort(id_O, o);
    return inbuf;
}

NetInfo *XilinxPacker::invert_net(NetInfo *toinv)
{
    if (toinv == nullptr)
        return nullptr;
    // If net is driven by an inverter, don't double-invert, which could cause problems with timing
    // and IOLOGIC packing
    if (toinv->driver.cell != nullptr && toinv->driver.cell->type == id_LUT1 &&
        int_or_default(toinv->driver.cell->params, id_INIT, 0) == 1) {
        NetInfo *preinv = toinv->driver.cell->getPort(id_I0);
        // If only one user, also sweep the inversion LUT to avoid packing issues
        if (toinv->users.entries() == 1) {
            packed_cells.insert(toinv->driver.cell->name);
            toinv->driver.cell->disconnectPort(id_I0);
            toinv->driver.cell->disconnectPort(id_O);
        }
        return preinv;
    } else {
        NetInfo *inv = ctx->createNet(ctx->idf("%s$inverted%d", toinv->name.c_str(ctx), autoidx++));
        create_lut(inv->name.str(ctx) + "$lut", {toinv}, inv, Property(1));
        return inv;
    }
}

std::pair<CellInfo *, PortRef> XilinxPacker::insert_pad_and_buf(CellInfo *npnr_io)
{
    // Given a nextpnr IO buffer, create a PAD instance and insert an IO buffer if one isn't already present
    std::pair<CellInfo *, PortRef> result;
    std::unique_ptr<CellInfo> pad_cell = std::make_unique<CellInfo>(ctx, npnr_io->name, id_PAD);
    pad_cell->addInout(id_PAD);
    // Copy IO attributes to pad
    for (auto &attr : npnr_io->attrs)
        pad_cell->attrs[attr.first] = attr.second;
    NetInfo *ionet = nullptr;
    PortRef iobuf;
    iobuf.cell = nullptr;
    if (npnr_io->type == ctx->id("$nextpnr_obuf") || npnr_io->type == ctx->id("$nextpnr_iobuf")) {
        ionet = npnr_io->getPort(id_I);
        if (ionet != nullptr && ionet->driver.cell != nullptr)
            if (toplevel_ports.count(ionet->driver.cell->type) &&
                toplevel_ports.at(ionet->driver.cell->type).count(ionet->driver.port)) {
                if (ionet->users.entries() > 1)
                    log_error("IO buffer '%s' is connected to more than a single top level IO pin.\n",
                              ionet->driver.cell->name.c_str(ctx));
                iobuf = ionet->driver;
            }
        pad_cell->attrs[id_X_IO_DIR] = std::string(npnr_io->type == ctx->id("$nextpnr_obuf") ? "OUT" : "INOUT");
    }
    if (npnr_io->type == ctx->id("$nextpnr_ibuf") || npnr_io->type == ctx->id("$nextpnr_iobuf")) {
        ionet = npnr_io->getPort(id_O);
        if (ionet != nullptr)
            for (auto &usr : ionet->users)
                if (toplevel_ports.count(usr.cell->type) && toplevel_ports.at(usr.cell->type).count(usr.port)) {
                    if (ionet->users.entries() > 1)
                        log_error("IO buffer '%s' is connected to more than a single top level IO pin.\n",
                                  usr.cell->name.c_str(ctx));
                    iobuf = usr;
                }
        pad_cell->attrs[id_X_IO_DIR] = std::string(npnr_io->type == ctx->id("$nextpnr_ibuf") ? "IN" : "INOUT");
    }

    if (!iobuf.cell) {
        // No IO buffer, need to create one
        log_error(
                "   IO port '%s' is missing an IO buffer, do you need to remove -noiopad from your Yosys arguments?\n",
                npnr_io->name.c_str(ctx));
    } else {
        log_info("    IO port '%s' driven by %s '%s'\n", npnr_io->name.c_str(ctx), iobuf.cell->type.c_str(ctx),
                 iobuf.cell->name.c_str(ctx));
    }

    NPNR_ASSERT(ionet != nullptr);

    for (auto &port : npnr_io->ports)
        npnr_io->disconnectPort(port.first);

    pad_cell->connectPort(id_PAD, ionet);
    if (iobuf.cell->ports.at(iobuf.port).net != ionet) {
        iobuf.cell->disconnectPort(iobuf.port);
        iobuf.cell->connectPort(iobuf.port, ionet);
    }

    result.first = pad_cell.get();
    result.second = iobuf;
    // delete the npnr io and then add the pad, to avoid a name conflict
    for (auto &port : npnr_io->ports) {
        npnr_io->disconnectPort(port.first);
    }
    ctx->cells.erase(npnr_io->name);

    ctx->cells[result.first->name] = std::move(pad_cell);

    return result;
}

// An UltraScale+ part's IO tile: an HD bank's (HDIO_*) or an HP bank's (HPIO_*).
static bool is_xcup_io_tile(const std::string &tile_type)
{
    return boost::starts_with(tile_type, "HDIO") || boost::starts_with(tile_type, "HPIO");
}

void XC7Packer::decompose_iob(CellInfo *xil_iob, bool is_hr, const std::string &iostandard)
{
    bool is_se_ibuf = xil_iob->type.in(id_IBUF, id_IBUF_IBUFDISABLE, id_IBUF_INTERMDISABLE);
    bool is_se_iobuf = xil_iob->type.in(id_IOBUF, id_IOBUF_DCIEN, id_IOBUF_INTERMDISABLE);
    bool is_se_obuf = xil_iob->type.in(id_OBUF, id_OBUFT);

    auto pad_site = [&](NetInfo *n) {
        for (auto user : n->users)
            if (user.cell->type == id_PAD)
                return uarch->get_bel_site(ctx->getBelByNameStr(user.cell->attrs[id_BEL].as_string()));
        NPNR_ASSERT_FALSE(("can't find PAD for net " + n->name.str(ctx)).c_str());
    };

    if (is_se_ibuf || is_se_iobuf) {
        log_info("Generating input buffer for '%s'\n", xil_iob->name.c_str(ctx));
        NetInfo *pad_net = xil_iob->getPort(is_se_iobuf ? id_IO : id_I);
        NPNR_ASSERT(pad_net != nullptr);
        auto site = pad_site(pad_net);
        if (!is_se_iobuf)
            xil_iob->disconnectPort(id_I);

        NetInfo *top_out = xil_iob->getPort(id_O);
        xil_iob->disconnectPort(id_O);

        IdString ibuf_type = id_IBUF;
        if (xil_iob->type.in(id_IBUF_IBUFDISABLE, id_IOBUF_DCIEN))
            ibuf_type = id_IBUF_IBUFDISABLE;
        if (xil_iob->type.in(id_IBUF_INTERMDISABLE, id_IOBUF_INTERMDISABLE))
            ibuf_type = id_IBUF_INTERMDISABLE;

        std::string tile = ctx->get_tile_type(site.tile).str(ctx);
        if (is_xcup_io_tile(tile)) {
            NetInfo *mid = ctx->createNet(int_name(xil_iob->name, "INBUF_O", true));
            CellInfo *inbuf = create_cell(id_INBUF, int_name(xil_iob->name, "INBUF", true));
            inbuf->type = id_IOB_INBUF;
            inbuf->connectPort(id_PAD, pad_net);
            inbuf->connectPort(id_O, mid);
            ctx->bindBel(uarch->get_site_bel(site, ctx->id("INBUF")), inbuf, STRENGTH_LOCKED);

            CellInfo *ctrl = create_cell(id_IBUFCTRL, int_name(xil_iob->name, "IBUFCTRL", true));
            ctrl->type = id_IOB_IBUFCTRL;
            ctrl->connectPort(id_I, mid);
            ctrl->connectPort(id_O, top_out);
            xil_iob->movePortTo(id_IBUFDISABLE, ctrl, id_IBUFDISABLE);
            ctx->bindBel(uarch->get_site_bel(site, ctx->id("IBUFCTRL")), ctrl, STRENGTH_LOCKED);
        } else {
            CellInfo *inbuf = insert_ibuf(int_name(xil_iob->name, "IBUF", is_se_iobuf), ibuf_type, pad_net, top_out);
            bool is_hp_bank = boost::contains(tile, "IOB18");
            if (is_hp_bank)
                ctx->bindBel(uarch->get_site_bel(site, ctx->id("IOB18.INBUF_DCIEN")), inbuf, STRENGTH_LOCKED);
            else
                ctx->bindBel(uarch->get_site_bel(site, ctx->id("IOB33.INBUF_EN")), inbuf, STRENGTH_LOCKED);
            xil_iob->movePortTo(id_IBUFDISABLE, inbuf, id_IBUFDISABLE);
            xil_iob->movePortTo(id_INTERMDISABLE, inbuf, id_INTERMDISABLE);
        }
    }

    if (is_se_obuf || is_se_iobuf) {
        log_info("Generating output buffer for '%s'\n", xil_iob->name.c_str(ctx));
        NetInfo *pad_net = xil_iob->getPort(is_se_iobuf ? id_IO : id_O);
        NPNR_ASSERT(pad_net != nullptr);
        auto site = pad_site(pad_net);
        xil_iob->disconnectPort(is_se_iobuf ? id_IO : id_O);
        bool has_dci = xil_iob->type == id_IOBUF_DCIEN;
        CellInfo *obuf = insert_obuf(
                int_name(xil_iob->name, (is_se_iobuf || xil_iob->type == id_OBUFT) ? "OBUFT" : "OBUF", !is_se_obuf),
                is_se_iobuf ? (has_dci ? id_OBUFT_DCIEN : id_OBUFT) : xil_iob->type, xil_iob->getPort(id_I), pad_net,
                xil_iob->getPort(id_T));
        std::string tile = ctx->get_tile_type(site.tile).str(ctx);
        bool is_hp_bank = boost::contains(tile, "IOB18");
        if (is_xcup_io_tile(tile))
            ctx->bindBel(uarch->get_site_bel(site, ctx->id("OUTBUF")), obuf, STRENGTH_LOCKED);
        else if (is_hp_bank)
            ctx->bindBel(uarch->get_site_bel(site, ctx->id("IOB18.OUTBUF_DCIEN")), obuf, STRENGTH_LOCKED);
        else
            ctx->bindBel(uarch->get_site_bel(site, ctx->id("IOB33.OUTBUF")), obuf, STRENGTH_LOCKED);
        xil_iob->movePortTo(id_DCITERMDISABLE, obuf, id_DCITERMDISABLE);
    }

    bool is_diff_ibuf = xil_iob->type.in(id_IBUFDS, id_IBUFGDS, id_IBUFDS_INTERMDISABLE, id_IBUFDS);
    // Complementary output OB is the N-side input buffer of the same pair.
    // These three are not IBUFDS: packing only the master leaves OB undriven
    // and the flow used to exit 0 with no input buffer in the bitstream.
    const bool is_diff_out_ibuf =
            xil_iob->type.in(id_IBUFDS_DIFF_OUT, id_IBUFDS_DIFF_OUT_IBUFDISABLE, id_IBUFDS_DIFF_OUT_INTERMDISABLE);
    bool is_diff_iobuf = xil_iob->type.in(id_IOBUFDS, id_IOBUFDS_DCIEN);
    bool is_diff_obuf = xil_iob->type.in(id_OBUFDS, id_OBUFTDS);

    const bool packs_diff_input = is_diff_ibuf || is_diff_out_ibuf || is_diff_iobuf;
    if (packs_diff_input) {
        NetInfo *pad_p_net = xil_iob->getPort(is_diff_iobuf ? id_IO : id_I);
        NPNR_ASSERT(pad_p_net != nullptr);
        auto site_p = pad_site(pad_p_net);
        NetInfo *pad_n_net = xil_iob->getPort(is_diff_iobuf ? id_IOB : id_IB);
        NPNR_ASSERT(pad_n_net != nullptr);
        std::string tile_p = ctx->get_tile_type(site_p.tile).str(ctx);
        bool is_iob18 = boost::contains(tile_p, "IOB18");

        const bool disconnect_diff_inputs = !is_diff_iobuf;
        if (disconnect_diff_inputs) {
            xil_iob->disconnectPort(id_I);
            xil_iob->disconnectPort(id_IB);
        }

        NetInfo *top_out = xil_iob->getPort(id_O);
        xil_iob->disconnectPort(id_O);

        if (is_xcup_io_tile(tile_p)) {
            auto site_n = pad_site(pad_n_net);
            // Locate the pair's DIFFINBUF BEL by tracing PAD_P -> PADOUT -> PAD_RES -> DIFF_IN_P.
            auto find_diffin_bel = [&](SiteIndex sp, SiteIndex sn) -> BelId {
                WireId wp = ctx->getBelPinWire(uarch->get_site_bel(sp, id_PAD), id_PAD);
                WireId wn = ctx->getBelPinWire(uarch->get_site_bel(sn, id_PAD), id_PAD);
                auto reach_diffin = [&](WireId w, IdString pin) -> pool<BelId> {
                    pool<BelId> out;
                    pool<WireId> seen{w};
                    std::vector<WireId> frontier{w};
                    for (int depth = 0; depth < 5; depth++) {
                        std::vector<WireId> next;
                        for (WireId cur : frontier) {
                            for (auto bp : ctx->getWireBelPins(cur))
                                if (bp.pin == pin && ctx->getBelType(bp.bel) == id_IOB_DIFFINBUF &&
                                    uarch->bel_name_in_site(bp.bel) == id_DIFFINBUF)
                                    out.insert(bp.bel);
                            for (PipId pip : ctx->getPipsDownhill(cur)) {
                                WireId dst = ctx->getPipDstWire(pip);
                                if (seen.insert(dst).second)
                                    next.push_back(dst);
                            }
                        }
                        frontier = std::move(next);
                    }
                    return out;
                };
                auto p_bels = reach_diffin(wp, ctx->id("DIFF_IN_P"));
                auto n_bels = reach_diffin(wn, ctx->id("DIFF_IN_N"));
                for (BelId b : p_bels)
                    if (n_bels.count(b))
                        return b;
                return BelId();
            };
            BelId diffin_bel = find_diffin_bel(site_p, site_n);
            if (diffin_bel == BelId())
                log_error("%s '%s': P site %s and N site %s do not form a differential pair in %s\n",
                          xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob), uarch->get_site_name(site_p).c_str(ctx),
                          uarch->get_site_name(site_n).c_str(ctx), tile_p.c_str());

            CellInfo *diffin = ctx->createCell(int_name(xil_iob->name, "DIFFINBUF", true), id_IOB_DIFFINBUF);
            diffin->addInput(ctx->id("DIFF_IN_P"));
            diffin->addInput(ctx->id("DIFF_IN_N"));
            diffin->addOutput(id_O);
            diffin->connectPort(ctx->id("DIFF_IN_P"), pad_p_net);
            diffin->connectPort(ctx->id("DIFF_IN_N"), pad_n_net);
            NetInfo *diff_o = ctx->createNet(int_name(xil_iob->name, "DIFFINBUF_O", true));
            diffin->connectPort(id_O, diff_o);
            for (IdString pname : {ctx->id("DIFF_TERM"), ctx->id("DIFF_TERM_ADV"), ctx->id("IBUF_LOW_PWR")}) {
                if (xil_iob->params.count(pname))
                    diffin->params[pname] = xil_iob->params.at(pname);
                if (xil_iob->attrs.count(pname))
                    diffin->attrs[pname] = xil_iob->attrs.at(pname);
            }
            ctx->bindBel(diffin_bel, diffin, STRENGTH_LOCKED);

            CellInfo *ctrl_p = create_cell(id_IBUFCTRL, int_name(xil_iob->name, "IBUFCTRL", true));
            ctrl_p->type = id_IOB_IBUFCTRL;
            ctrl_p->connectPort(id_I, diff_o);
            ctrl_p->connectPort(id_O, top_out);
            xil_iob->movePortTo(id_IBUFDISABLE, ctrl_p, id_IBUFDISABLE);
            ctx->bindBel(uarch->get_site_bel(site_p, ctx->id("IBUFCTRL")), ctrl_p, STRENGTH_LOCKED);

            if (is_diff_out_ibuf) {
                NetInfo *top_ob = xil_iob->getPort(id_OB);
                xil_iob->disconnectPort(id_OB);
                diffin->addOutput(ctx->id("O_B"));
                NetInfo *diff_ob = ctx->createNet(int_name(xil_iob->name, "DIFFINBUF_OB", true));
                diffin->connectPort(ctx->id("O_B"), diff_ob);
                CellInfo *ctrl_n = create_cell(id_IBUFCTRL, int_name(xil_iob->name, "IBUFCTRL_N", true));
                ctrl_n->type = id_IOB_IBUFCTRL;
                ctrl_n->connectPort(id_I, diff_ob);
                if (top_ob != nullptr && top_ob->users.entries() > 0)
                    ctrl_n->connectPort(id_O, top_ob);
                ctx->bindBel(uarch->get_site_bel(site_n, ctx->id("IBUFCTRL")), ctrl_n, STRENGTH_LOCKED);
            }
        } else {
        // Stay on IBUFDS for every DIFF_OUT variant. That rule maps IB to
        // DIFFI_IN. IBUFDS_INTERMDISABLE_INT's rule does not, so the N pad
        // would not reach the differential input. IBUFDISABLE and
        // INTERMDISABLE are bel ports of those names and survive the IBUFDS
        // transform. There is no constid for an IBUFDISABLE-only diff cell.
        const IdString ibuf_type = id_IBUFDS;
        CellInfo *inbuf = insert_diffibuf(int_name(xil_iob->name, "IBUF", is_se_iobuf), ibuf_type,
                                          {pad_p_net, pad_n_net}, top_out);
        if (is_iob18) {
            ctx->bindBel(uarch->get_site_bel(site_p, ctx->id("IOB18M.INBUF_DCIEN")), inbuf, STRENGTH_LOCKED);
            inbuf->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB18M");
        } else {
            ctx->bindBel(uarch->get_site_bel(site_p, ctx->id("IOB33M.INBUF_EN")), inbuf, STRENGTH_LOCKED);
            inbuf->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB33M");
        }

        // OB is a second differential receiver on the N site, with I and IB
        // swapped against the master. Vivado expands IBUFDS_DIFF_OUT that way
        // (master IOB33M.INBUF_EN I=P IB=N, slave IOB33S.INBUF_EN I=N IB=P)
        // and the complement leaves the tile on IOB_IBUF1. A single-ended
        // buffer on the N pad is not that receiver. The bel names below are
        // created only on this path: an unconditional id would shift every
        // later id and move place and route of every design.
        const bool has_complement = is_diff_out_ibuf;
        if (has_complement) {
            // IOB18 INBUF_DCIEN has IBUFDISABLE and no INTERMDISABLE port.
            // Dropping the port would build a buffer that ignores it.
            const bool hp_interm_unsupported = is_iob18 && xil_iob->type == id_IBUFDS_DIFF_OUT_INTERMDISABLE;
            if (hp_interm_unsupported)
                log_error("%s '%s' has no packer on a high-performance bank: the IOB18 input buffer has no "
                          "INTERMDISABLE port.\n",
                          xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob));
            NetInfo *top_ob = xil_iob->getPort(id_OB);
            xil_iob->disconnectPort(id_OB);
            const bool complement_drives = top_ob != nullptr && top_ob->users.entries() > 0;
            log_info("Generating complementary input buffer for '%s'\n", xil_iob->name.c_str(ctx));
            auto site_n = pad_site(pad_n_net);
            const bool same_tile = site_p.tile == site_n.tile;
            IdString slave_bel_name;
            const bool n_side_is_hp = is_iob18;
            if (n_side_is_hp)
                slave_bel_name = ctx->id("IOB18S.INBUF_DCIEN");
            else
                slave_bel_name = ctx->id("IOB33S.INBUF_EN");
            BelId slave_bel = uarch->get_site_bel(site_n, slave_bel_name);
            const bool slave_inbuf_present = slave_bel != BelId();
            const bool complement_placeable = same_tile && slave_inbuf_present;
            const bool complement_unplaceable = !complement_placeable;
            if (complement_unplaceable)
                log_error("%s '%s' cannot be placed: OB is the input buffer of the N pin, and %s.\n"
                          "       Constrain I to an IO_L<n>P_... pin and IB to the matching IO_L<n>N_... pin\n"
                          "       of the same pair (see package_pins.csv for the part).\n",
                          xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob),
                          !same_tile ? "the two pins are not the two halves of one differential pair"
                                     : "its N side is constrained to a P (master) pin");
            // I = N pad, IB = P pad. insert_diffibuf takes {I, IB}.
            // An unused OB still has the N-site receiver; its OUT stays open,
            // which is how Vivado leaves the cell when nothing reads OB.
            NetInfo *slave_out = complement_drives ? top_ob : nullptr;
            CellInfo *slave = insert_diffibuf(int_name(xil_iob->name, "IBUF_N", true), ibuf_type,
                                              {pad_n_net, pad_p_net}, slave_out);
            ctx->bindBel(slave_bel, slave, STRENGTH_LOCKED);
            const bool slave_attr_is_hp = is_iob18;
            if (slave_attr_is_hp)
                slave->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB18S");
            else
                slave->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB33S");
            // Vivado ties IBUFDISABLE and INTERMDISABLE to both halves.
            // One half alone leaves IBUFDISABLE.I / INTERMDISABLE.I off the other.
            xil_iob->movePortTo(id_IBUFDISABLE, inbuf, id_IBUFDISABLE);
            xil_iob->movePortTo(id_INTERMDISABLE, inbuf, id_INTERMDISABLE);
            auto share_input = [&](IdString port) {
                NetInfo *net = inbuf->getPort(port);
                const bool no_net = net == nullptr;
                if (no_net)
                    return;
                const bool slave_missing_port = !slave->ports.count(port);
                if (slave_missing_port) {
                    slave->ports[port].name = port;
                    slave->ports[port].type = PORT_IN;
                }
                slave->connectPort(port, net);
            };
            share_input(id_IBUFDISABLE);
            share_input(id_INTERMDISABLE);
        }
        }
    }

    const bool packs_diff_output = is_diff_obuf || is_diff_iobuf;
    if (packs_diff_output) {
        // FIXME: true diff outputs
        NetInfo *pad_p_net = xil_iob->getPort(is_diff_iobuf ? id_IO : id_O);
        NPNR_ASSERT(pad_p_net != nullptr);
        auto site_p = pad_site(pad_p_net);
        NetInfo *pad_n_net = xil_iob->getPort(is_diff_iobuf ? id_IOB : id_OB);
        NPNR_ASSERT(pad_n_net != nullptr);
        auto site_n = pad_site(pad_n_net);
        std::string tile_p = ctx->get_tile_type(site_p.tile).str(ctx);
        if (is_xcup_io_tile(tile_p)) {
            const IdString id_diffout_type = ctx->id("HPIOBDIFFOUTBUF_DIFFOUTBUF");
            auto find_diffout_bel = [&](SiteIndex sp, SiteIndex sn) -> BelId {
                WireId wp = ctx->getBelPinWire(uarch->get_site_bel(sp, id_PAD), id_PAD);
                WireId wn = ctx->getBelPinWire(uarch->get_site_bel(sn, id_PAD), id_PAD);
                auto reach_up = [&](WireId w, IdString pin) -> pool<BelId> {
                    pool<BelId> out;
                    pool<WireId> seen{w};
                    std::vector<WireId> frontier{w};
                    for (int depth = 0; depth < 5; depth++) {
                        std::vector<WireId> next;
                        for (WireId cur : frontier) {
                            for (auto bp : ctx->getWireBelPins(cur))
                                if (bp.pin == pin && ctx->getBelType(bp.bel) == id_diffout_type)
                                    out.insert(bp.bel);
                            for (PipId pip : ctx->getPipsUphill(cur)) {
                                WireId src = ctx->getPipSrcWire(pip);
                                if (seen.insert(src).second)
                                    next.push_back(src);
                            }
                        }
                        frontier = std::move(next);
                    }
                    return out;
                };
                auto p_bels = reach_up(wp, ctx->id("AOUT"));
                auto n_bels = reach_up(wn, ctx->id("BOUT"));
                for (BelId b : p_bels)
                    if (n_bels.count(b))
                        return b;
                return BelId();
            };
            BelId diffout_bel = find_diffout_bel(site_p, site_n);
            if (diffout_bel == BelId())
                log_error("%s '%s': P site %s and N site %s have no HPIOBDIFFOUTBUF pair in %s "
                          "(HDIO banks do not support true differential outputs)\n",
                          xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob), uarch->get_site_name(site_p).c_str(ctx),
                          uarch->get_site_name(site_n).c_str(ctx), tile_p.c_str());

            xil_iob->disconnectPort(is_diff_iobuf ? id_IO : id_O);
            xil_iob->disconnectPort(is_diff_iobuf ? id_IOB : id_OB);

            CellInfo *diffout = ctx->createCell(int_name(xil_iob->name, "DIFFOUTBUF", true), id_diffout_type);
            diffout->addInput(ctx->id("O_B"));
            diffout->addOutput(ctx->id("AOUT"));
            diffout->addOutput(ctx->id("BOUT"));
            diffout->connectPort(ctx->id("O_B"), xil_iob->getPort(id_I));
            if (is_diff_iobuf || xil_iob->type == id_OBUFTDS) {
                diffout->addInput(id_TRI);
                diffout->connectPort(id_TRI, xil_iob->getPort(id_T));
            }
            diffout->connectPort(ctx->id("AOUT"), pad_p_net);
            diffout->connectPort(ctx->id("BOUT"), pad_n_net);
            ctx->bindBel(diffout_bel, diffout, STRENGTH_LOCKED);
            xil_iob->disconnectPort(id_DCITERMDISABLE);
        } else {
        bool is_iob18 = boost::contains(tile_p, "IOB18");

        // Name a pad the way the user wrote it, so a placement complaint can be traced
        // back to a line of XDC rather than to a site number. (port of nextpnr-xilinx
        // 0ebf6394)
        auto pad_desc = [&](NetInfo *n, SiteIndex site) {
            for (auto user : n->users) {
                bool is_pad_cell = user.cell->type == id_PAD;
                if (!is_pad_cell)
                    continue;
                std::string d = "'" + user.cell->name.str(ctx) + "'";
                bool has_package_pin = user.cell->attrs.count(id_PACKAGE_PIN);
                bool has_loc = user.cell->attrs.count(id_LOC);
                if (has_package_pin)
                    d += " (package pin " + user.cell->attrs.at(id_PACKAGE_PIN).as_string() + ")";
                else if (has_loc)
                    d += " (package pin " + user.cell->attrs.at(id_LOC).as_string() + ")";
                return d + " at site " + uarch->get_site_name(site).str(ctx);
            }
            return std::string("<unknown pad>");
        };

        // A differential pair is the master (P) and slave (N) site of one IOB tile, and
        // only the master site carries the M bels.  Constraining P to an N pin, or
        // splitting the pair across two tiles, therefore failed much later as an
        // uncaught std::out_of_range out of bindBel -- no pin names, no hint of the
        // swap.  Check it up front and say what is wrong.
        //
        // Each site is classified by its OWN tile type: a split pair can put P in an
        // IOB33 tile and N in an IOB18 one, and judging N by P's tile type would look
        // for an IOB33S bel in an IOB18 site and misreport a valid slave as a master.
        auto site_is_iob18 = [&](SiteIndex site) {
            return boost::contains(ctx->get_tile_type(site.tile).str(ctx), "IOB18");
        };
        auto check_diff_pair = [&](NetInfo *p_net, NetInfo *n_net, SiteIndex p_site, SiteIndex n_site) {
            IdString m_bel = site_is_iob18(p_site) ? ctx->id("IOB18M.OUTBUF_DCIEN") : ctx->id("IOB33M.OUTBUF");
            IdString s_bel = site_is_iob18(n_site) ? ctx->id("IOB18S.O_ININV") : ctx->id("IOB33S.O_ININV");
            bool p_is_master = uarch->get_site_bel(p_site, m_bel) != BelId();
            bool n_is_slave = uarch->get_site_bel(n_site, s_bel) != BelId();
            bool same_tile = p_site.tile == n_site.tile;
            bool is_valid_pair = p_is_master && n_is_slave && same_tile;
            if (is_valid_pair)
                return;
            const char *why = !p_is_master ? "its P side is constrained to the N (slave) pin of a pair"
                            : !n_is_slave ? "its N side is constrained to a P (master) pin"
                                          : "the two pins are not the two halves of one differential pair";
            log_error("%s '%s' cannot be placed: %s.\n"
                      "       P side: %s\n"
                      "       N side: %s\n"
                      "       Constrain the P port to an IO_L<n>P_... pin and the N port to the matching\n"
                      "       IO_L<n>N_... pin of the same pair (see package_pins.csv for the part).\n",
                      xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob), why,
                      pad_desc(p_net, p_site).c_str(), pad_desc(n_net, n_site).c_str());
        };

        check_diff_pair(pad_p_net, pad_n_net, site_p, site_n);

        xil_iob->disconnectPort(is_diff_iobuf ? id_IO : id_O);
        xil_iob->disconnectPort(is_diff_iobuf ? id_IOB : id_OB);

        NetInfo *inv_i = create_internal_net(xil_iob->name, is_diff_obuf ? "I_B" : "OBUFTDS$subnet$I_B");
        CellInfo *inv = insert_outinv(int_name(xil_iob->name, is_diff_obuf ? "INV" : "OBUFTDS$subcell$INV"),
                                      xil_iob->getPort(id_I), inv_i);
        if (is_iob18) {
            ctx->bindBel(uarch->get_site_bel(site_n, ctx->id("IOB18S.O_ININV")), inv, STRENGTH_LOCKED);
            inv->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB18S");
        } else {
            ctx->bindBel(uarch->get_site_bel(site_n, ctx->id("IOB33S.O_ININV")), inv, STRENGTH_LOCKED);
            inv->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB33S");
        }

        bool has_dci = xil_iob->type.in(id_IOBUFDS_DCIEN, id_IOBUFDSE3);

        CellInfo *obuf_p = insert_obuf(
                int_name(xil_iob->name, is_diff_obuf ? "P" : "OBUFTDS$subcell$P"),
                (is_diff_iobuf || (xil_iob->type == id_OBUFTDS)) ? (has_dci ? id_OBUFT_DCIEN : id_OBUFT) : id_OBUF,
                xil_iob->getPort(id_I), pad_p_net, xil_iob->getPort(id_T));

        if (is_iob18) {
            ctx->bindBel(uarch->get_site_bel(site_p, ctx->id("IOB18M.OUTBUF_DCIEN")), obuf_p, STRENGTH_LOCKED);
            obuf_p->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB18M");
        } else {
            ctx->bindBel(uarch->get_site_bel(site_p, ctx->id("IOB33M.OUTBUF")), obuf_p, STRENGTH_LOCKED);
            obuf_p->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB33M");
        }
        obuf_p->connectPort(id_DCITERMDISABLE, xil_iob->getPort(id_DCITERMDISABLE));

        CellInfo *obuf_n = insert_obuf(
                int_name(xil_iob->name, is_diff_obuf ? "N" : "OBUFTDS$subcell$N"),
                (is_diff_iobuf || (xil_iob->type == id_OBUFTDS)) ? (has_dci ? id_OBUFT_DCIEN : id_OBUFT) : id_OBUF,
                inv_i, pad_n_net, xil_iob->getPort(id_T));

        if (is_iob18) {
            ctx->bindBel(uarch->get_site_bel(site_n, ctx->id("IOB18S.OUTBUF_DCIEN")), obuf_n, STRENGTH_LOCKED);
            obuf_n->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB18S");
        } else {
            ctx->bindBel(uarch->get_site_bel(site_n, ctx->id("IOB33S.OUTBUF")), obuf_n, STRENGTH_LOCKED);
            obuf_n->attrs[id_X_IOB_SITE_TYPE] = std::string("IOB33S");
        }
        obuf_n->connectPort(id_DCITERMDISABLE, xil_iob->getPort(id_DCITERMDISABLE));

        xil_iob->disconnectPort(id_DCITERMDISABLE);
        }
    }

    // pins.cc accepts several primitives this function does not decompose.
    // Deleting the cell afterwards used to leave a bitstream with no buffer
    // and a zero exit status.  Say so instead.
    const bool iob_was_decomposed = is_se_ibuf || is_se_iobuf || is_se_obuf || is_diff_ibuf || is_diff_out_ibuf ||
                                    is_diff_iobuf || is_diff_obuf;
    const bool primitive_is_unpacked = !iob_was_decomposed;
    if (primitive_is_unpacked)
        log_error("%s '%s' has no packer. The design would otherwise build with this primitive deleted and no "
                  "buffer in the bitstream.\n",
                  xil_iob->type.c_str(ctx), ctx->nameOf(xil_iob));
}

// The fabric clock buffers an IBUFDS_GTE2 output can drive, through the
// buffer's one wire to the fabric (MGTCLKOUT).  pack_io runs before
// prepare_clocking(), so the users are still the primitives of the design:
// BUFGCE, BUFGCTRL and the BUFGMUX family have not become BUFGCTRL yet.  The
// BUFGMUX names have no constid, so the type is compared as a string, as
// prepare_clocking() does; that interns no id.
static const std::vector<std::string> ibufds_gte2_fabric_buffers{
        "BUFG", "BUFGCE", "BUFGCTRL", "BUFGMUX", "BUFGMUX_1", "BUFGMUX_CTRL", "BUFH", "BUFHCE", "BUFR"};

static bool is_ibufds_gte2_fabric_buffer(const Context *ctx, IdString type)
{
    const std::string &name = type.str(ctx);
    return std::find(ibufds_gte2_fabric_buffers.begin(), ibufds_gte2_fabric_buffers.end(), name) !=
           ibufds_gte2_fabric_buffers.end();
}

static std::string ibufds_gte2_fabric_buffer_list() { return boost::algorithm::join(ibufds_gte2_fabric_buffers, "/"); }

void XC7Packer::pack_io()
{
    log_info("Inserting IO buffers..\n");

    get_top_level_pins(ctx, toplevel_ports);
    // Insert PAD cells on top level IO, and IO buffers where one doesn't exist already
    std::vector<CellInfo *> npnr_io;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == ctx->id("$nextpnr_ibuf") || ci->type == ctx->id("$nextpnr_iobuf") ||
            ci->type == ctx->id("$nextpnr_obuf"))
            npnr_io.push_back(ci);
    }
    std::vector<std::pair<CellInfo *, PortRef>> pad_and_buf;
    for (auto ci : npnr_io) {
        auto pair = insert_pad_and_buf(ci);
        if (boost::starts_with(ctx->args.device, "xcku") && pair.second.cell != nullptr) {
            CellInfo *buf = pair.second.cell;
            // UltraScale+ GT refclk and serial pads live inside GTYE4_COMMON/GTYE4_CHANNEL sites.
            // Yosys cells_xtra.v omits (* iopad_external_pin *) on GTYE4_CHANNEL serial pins, so
            // iopadmap wraps GTYRXP/N in IBUF and GTYTXP/N in OBUF; unwrap those too.
            // Do not copy PACKAGE_PIN onto gt: apply_loc_constraints skips cells with PACKAGE_PIN.
            CellInfo *gt = nullptr;
            IdString gt_port;
            if (buf->type == id_IBUFDS_GTE4 || buf->type.str(ctx) == "GTYE4_CHANNEL") {
                gt = buf;
                gt_port = pair.second.port;
            } else if (buf->type == id_IBUF) {
                NetInfo *o = buf->getPort(id_O);
                if (o != nullptr && o->users.entries() == 1) {
                    const PortRef &u = *o->users.begin();
                    if (u.cell->type.str(ctx) == "GTYE4_CHANNEL" &&
                        (u.port == ctx->id("GTYRXP") || u.port == ctx->id("GTYRXN"))) {
                        gt = u.cell;
                        gt_port = u.port;
                    }
                }
            } else if (buf->type == id_OBUF) {
                NetInfo *in = buf->getPort(id_I);
                if (in != nullptr && in->driver.cell != nullptr &&
                    in->driver.cell->type.str(ctx) == "GTYE4_CHANNEL" &&
                    (in->driver.port == ctx->id("GTYTXP") || in->driver.port == ctx->id("GTYTXN"))) {
                    gt = in->driver.cell;
                    gt_port = in->driver.port;
                }
            }
            if (gt != nullptr) {
                CellInfo *pad = pair.first;
                gt->disconnectPort(gt_port);
                pad->disconnectPort(id_PAD);
                packed_cells.insert(pad->name);
                if (buf != gt) {
                    buf->disconnectPort(id_I);
                    buf->disconnectPort(id_O);
                    packed_cells.insert(buf->name);
                }
                continue;
            }
        }
        pad_and_buf.push_back(pair);
    }
    flush_cells();
    pool<BelId> used_io_bels;
    dict<std::string, std::string> io_bel_owner; // bel name -> IO cell name
    for (auto &iob : pad_and_buf) {
        CellInfo *pad = iob.first;
        // Process location constraints
        if (pad->attrs.count(id_PACKAGE_PIN)) {
            // Copy first: inserting LOC can reallocate the dict that the reference points into.
            const Property package_pin = pad->attrs.at(id_PACKAGE_PIN);
            pad->attrs[id_LOC] = package_pin;
        }
        if (pad->attrs.count(id_LOC)) {
            std::string loc = pad->attrs.at(id_LOC).to_string();
            BelId bel = ctx->get_package_pin_bel(ctx->id(loc));
            if (bel == BelId())
                log_error("Unable to constrain IO '%s', device does not have a pin named '%s'\n", pad->name.c_str(ctx),
                          loc.c_str());
            log_info("    Constraining '%s' to pad '%s'\n", pad->name.c_str(ctx), ctx->nameOfBel(bel));
            pad->attrs[id_BEL] = std::string(ctx->nameOfBel(bel));
        }
        // A pad whose site is already fixed (by LOC/PACKAGE_PIN) is the only
        // kind that can collide with another pad: an unconstrained one is
        // handed a free bel elsewhere.  Two ports (or one port twice) on one
        // package pin therefore collide here, and only one can actually reach
        // the pad -- say so in the names the user wrote, before the placer
        // reports it as a bel collision between $iopadmap$... cells.
        // (Port of nextpnr-xilinx 9efb656d, fixes #8.)
        bool pad_site_fixed = pad->attrs.count(id_BEL) != 0;
        if (pad_site_fixed) {
            const std::string bel_name = pad->attrs.at(id_BEL).as_string();
            auto owner = io_bel_owner.find(bel_name);
            bool site_already_claimed = owner != io_bel_owner.end();
            if (site_already_claimed) {
                const std::string loc =
                        pad->attrs.count(id_LOC) ? pad->attrs.at(id_LOC).as_string() : std::string("?");
                log_warning("Conflicting outputs: IO '%s' and IO '%s' are both constrained to package pin '%s' "
                            "(site '%s'); only one of them can drive the pad\n",
                            pad->name.c_str(ctx), owner->second.c_str(), loc.c_str(), bel_name.c_str());
            } else {
                io_bel_owner.emplace(bel_name, pad->name.str(ctx));
            }
            used_io_bels.insert(ctx->getBelByNameStr(bel_name));
        }
    }
    // A differential buffer with only one of its two ports on a package pin:
    // the other port goes on the other pin of the pair, as Vivado does (with P
    // alone, and with N alone). A pair is the master (P) and the slave (N) site
    // of one IOB tile, as check_diff_pair() below has it. Only a pad nothing
    // constrained gets here, so a design that sets both ports, or has no
    // differential buffer, is not affected.
    auto is_n_port = [&](const PortRef &buf) {
        const bool is_ibuf_n = buf.port == id_IB && buf.cell->type.in(id_IBUFDS, id_IBUFGDS, id_IBUFDS_INTERMDISABLE);
        const bool is_iobuf_n =
                buf.port == id_IOB && buf.cell->type.in(id_IOBUFDS, id_IOBUFDS_DCIEN, id_IOBUFDS_DIFF_OUT,
                                                        id_IOBUFDS_DIFF_OUT_DCIEN, id_IOBUFDS_DIFF_OUT_INTERMDISABLE);
        const bool is_obuf_n = buf.port == id_OB && buf.cell->type.in(id_OBUFDS, id_OBUFTDS);
        return is_ibuf_n || is_iobuf_n || is_obuf_n;
    };
    auto is_p_port = [&](const PortRef &buf) {
        const bool is_ibuf_p = buf.port == id_I && buf.cell->type.in(id_IBUFDS, id_IBUFGDS, id_IBUFDS_INTERMDISABLE);
        const bool is_iobuf_p =
                buf.port == id_IO && buf.cell->type.in(id_IOBUFDS, id_IOBUFDS_DCIEN, id_IOBUFDS_DIFF_OUT,
                                                       id_IOBUFDS_DIFF_OUT_DCIEN, id_IOBUFDS_DIFF_OUT_INTERMDISABLE);
        const bool is_obuf_p = buf.port == id_O && buf.cell->type.in(id_OBUFDS, id_OBUFTDS);
        return is_ibuf_p || is_iobuf_p || is_obuf_p;
    };
    auto other_port = [&](IdString port) {
        return port == id_IB    ? id_I
               : port == id_IOB ? id_IO
               : port == id_OB  ? id_O
               : port == id_I   ? id_IB
               : port == id_IO  ? id_IOB
                                : id_OB;
    };
    auto package_pin_of = [&](BelId bel) {
        const PadInfoPOD *pin = ctx->get_bel_package_pin(bel);
        return pin ? IdString(pin->package_pin).str(ctx) : std::string();
    };
    for (auto &iob : pad_and_buf) {
        CellInfo *pad = iob.first;
        const bool pad_is_placed = pad->attrs.count(id_BEL) != 0;
        const bool pad_is_n = !pad_is_placed && is_n_port(iob.second);
        const bool pad_is_p = !pad_is_placed && !pad_is_n && is_p_port(iob.second);
        const bool pad_is_half_of_a_pair = pad_is_n || pad_is_p;
        if (!pad_is_half_of_a_pair)
            continue;
        const IdString partner_port = other_port(iob.second.port);
        CellInfo *partner = nullptr;
        for (auto &other : pad_and_buf) {
            const bool is_the_partner = other.second.cell == iob.second.cell && other.second.port == partner_port;
            if (is_the_partner)
                partner = other.first;
        }
        const bool partner_is_placed = partner != nullptr && partner->attrs.count(id_BEL) != 0;
        if (!partner_is_placed)
            continue; // reported below as an unconstrained IO
        const char *side = pad_is_n ? "N" : "P";
        const char *partner_side = pad_is_n ? "P" : "N";
        const BelId partner_bel = ctx->getBelByNameStr(partner->attrs.at(id_BEL).as_string());
        const std::string partner_pin = package_pin_of(partner_bel);
        const std::string partner_bel_in_site = uarch->bel_name_in_site(partner_bel).str(ctx);
        const std::string bank = partner_bel_in_site.substr(0, 5); // IOB33 or IOB18
        const std::string partner_wants = bank + (pad_is_n ? "M.PAD" : "S.PAD");
        const bool partner_is_on_its_side_of_a_pair = partner_bel_in_site == partner_wants;
        if (!partner_is_on_its_side_of_a_pair)
            log_error("%s '%s': the %s port '%s' has no package pin, and the %s port '%s' is on %s, which is not the "
                      "%s pin of a differential pair. Give the %s port its pin, or put the %s port on an "
                      "IO_L<n>%s_... pin.\n",
                      iob.second.cell->type.c_str(ctx), ctx->nameOf(iob.second.cell), side, ctx->nameOf(pad),
                      partner_side, ctx->nameOf(partner), partner_pin.c_str(), partner_side, side, partner_side,
                      partner_side);
        const std::string wanted_bel_in_site = bank + (pad_is_n ? "S.PAD" : "M.PAD");
        BelId bel;
        const auto &tile_data = chip_tile_info(ctx->chip_info, partner_bel.tile);
        for (int32_t i = 0; i < tile_data.bels.ssize(); i++) {
            const BelId candidate(partner_bel.tile, i);
            const bool is_the_other_pad = uarch->bel_name_in_site(candidate).str(ctx) == wanted_bel_in_site;
            if (is_the_other_pad)
                bel = candidate;
        }
        const std::string pin = bel != BelId() ? package_pin_of(bel) : std::string();
        const bool package_bonds_the_pin = !pin.empty();
        if (!package_bonds_the_pin)
            log_error("%s '%s': the %s port '%s' has no package pin, and the %s site of the pair of '%s' on %s has "
                      "no pin in this package. Give the %s port its pin.\n",
                      iob.second.cell->type.c_str(ctx), ctx->nameOf(iob.second.cell), side, ctx->nameOf(pad), side,
                      ctx->nameOf(partner), partner_pin.c_str(), side);
        const bool pin_is_taken = used_io_bels.count(bel) != 0;
        if (pin_is_taken)
            log_error("%s '%s': the %s port '%s' has no package pin, and %s, the %s pin of the pair of '%s' on %s, "
                      "is already used by IO '%s'.\n",
                      iob.second.cell->type.c_str(ctx), ctx->nameOf(iob.second.cell), side, ctx->nameOf(pad),
                      pin.c_str(), side, ctx->nameOf(partner), partner_pin.c_str(),
                      io_bel_owner.at(ctx->nameOfBel(bel)).c_str());
        log_info("    Constraining '%s' to pad '%s' (%s, the %s pin of the pair of '%s' on %s)\n", ctx->nameOf(pad),
                 ctx->nameOfBel(bel), pin.c_str(), side, ctx->nameOf(partner), partner_pin.c_str());
        pad->attrs[id_PACKAGE_PIN] = pin;
        pad->attrs[id_LOC] = pin;
        pad->attrs[id_BEL] = std::string(ctx->nameOfBel(bel));
        used_io_bels.insert(bel);
        io_bel_owner.emplace(ctx->nameOfBel(bel), pad->name.str(ctx));
    }
    // The two ports of a differential buffer share one standard, and the XDC
    // may give it to either of them, as Vivado takes it: a port without one
    // takes its partner's (every pad needs one, check_valid_pad). Two
    // different standards are an error: decomposing the buffer mixed them,
    // and Vivado keeps the one set last, an order the netlist does not have.
    for (auto &iob : pad_and_buf) {
        const bool pad_is_n = is_n_port(iob.second);
        if (!pad_is_n)
            continue;
        CellInfo *pad = iob.first;
        const IdString partner_port = other_port(iob.second.port);
        CellInfo *partner = nullptr;
        for (auto &other : pad_and_buf) {
            const bool is_the_partner = other.second.cell == iob.second.cell && other.second.port == partner_port;
            if (is_the_partner)
                partner = other.first;
        }
        const bool pair_has_no_p_port = partner == nullptr;
        if (pair_has_no_p_port)
            continue;
        const bool pad_has_an_iostandard = pad->attrs.count(id_IOSTANDARD) != 0;
        const bool partner_has_an_iostandard = partner->attrs.count(id_IOSTANDARD) != 0;
        const bool only_the_partner_has_one = partner_has_an_iostandard && !pad_has_an_iostandard;
        if (only_the_partner_has_one)
            pad->attrs[id_IOSTANDARD] = partner->attrs.at(id_IOSTANDARD);
        const bool only_the_pad_has_one = pad_has_an_iostandard && !partner_has_an_iostandard;
        if (only_the_pad_has_one)
            partner->attrs[id_IOSTANDARD] = pad->attrs.at(id_IOSTANDARD);
        const bool standards_differ = pad_has_an_iostandard && partner_has_an_iostandard &&
                                      pad->attrs.at(id_IOSTANDARD) != partner->attrs.at(id_IOSTANDARD);
        if (standards_differ)
            log_error("%s '%s': its P port '%s' has IOSTANDARD %s and its N port '%s' has %s; the two ports of a "
                      "differential pair have one standard.\n",
                      iob.second.cell->type.c_str(ctx), ctx->nameOf(iob.second.cell), ctx->nameOf(partner),
                      partner->attrs.at(id_IOSTANDARD).as_string().c_str(), ctx->nameOf(pad),
                      pad->attrs.at(id_IOSTANDARD).as_string().c_str());
    }
    // Constrain unconstrained IO
    for (auto &iob : pad_and_buf) {
        CellInfo *pad = iob.first;
        if (!pad->attrs.count(id_BEL)) {
            log_error("FIXME: unconstrained IO not supported (pad %s)\n", ctx->nameOf(pad));
        }
    }
    // Decompose macro IO primitives to smaller primitives that map logically to the actual IO Bels
    for (auto &iob : pad_and_buf) {
        auto pad_cell = iob.first;
        auto buf_cell = iob.second.cell;
        if (packed_cells.count(buf_cell->name))
            continue;

        // GT clock buffers: constrain the IBUFDS_GTE2 to the GT tile's
        // dedicated buffer site, then cluster the consumers (port of
        // nextpnr-xilinx pack_io_xc7.cc)
        if (buf_cell->type == id_IBUFDS_GTE2) {
            // Both halves of the differential pair name the same buffer, so
            // this branch is reached twice.  It used to fall out the second
            // time because the first pass added the cell to packed_cells; now
            // that the cell is kept, the fact that it is already bound is what
            // says the work is done.  Without this it is constrained twice and
            // the second bindBel asserts on an occupied bel.
            if (buf_cell->bel != BelId())
                continue;
            BelId pad_bel;
            if (pad_cell->attrs.count(id_BEL))
                pad_bel = ctx->getBelByNameStr(pad_cell->attrs.at(id_BEL).as_string());
            if (pad_bel == BelId())
                log_error("IBUFDS_GTE2 pad %s is not constrained\n", pad_cell->name.c_str(ctx));
            constrain_ibufds_gt_site(buf_cell, pad_bel);
            NetInfo *net = buf_cell->getPort(id_O);
            // ODIV2 is the reference clock divided by two.  The port name is
            // taken from the cell, as in pack_clocking, so this does not intern
            // a new id.
            NetInfo *odiv2 = nullptr;
            for (auto &port : buf_cell->ports) {
                const bool port_is_odiv2 = port.first.str(ctx) == "ODIV2";
                if (port_is_odiv2)
                    odiv2 = port.second.net;
            }
            const bool no_output_connected = net == nullptr && odiv2 == nullptr;
            if (no_output_connected)
                log_error("IBUFDS_GTE2 instance %s has neither O nor ODIV2 connected\n", buf_cell->name.c_str(ctx));
            // Accepted silicon-legal consumers: GTPE2/GTXE2_COMMON (QPLL
            // clustering), GTXE2_CHANNEL direct (CPLL mode), or a fabric
            // clock buffer (MGT REFCLK straight into one of
            // ibufds_gte2_fabric_buffers).
            CellInfo *gt_common = nullptr;
            bool has_gtxe2_channel_direct = false, has_bufg_direct = false;
            const bool o_connected = net != nullptr;
            if (o_connected) {
                for (auto &usr : net->users) {
                    const bool is_gt_common = usr.cell->type.in(id_GTPE2_COMMON, id_GTXE2_COMMON);
                    const bool is_gt_channel = usr.cell->type.in(id_GTPE2_CHANNEL, id_GTXE2_CHANNEL);
                    const bool is_fabric_clock_buffer = is_ibufds_gte2_fabric_buffer(ctx, usr.cell->type);
                    if (is_gt_common)
                        gt_common = usr.cell;
                    else if (is_gt_channel)
                        has_gtxe2_channel_direct = true;
                    else if (is_fabric_clock_buffer)
                        has_bufg_direct = true;
                }
            }
            // ODIV2 has no path to a transceiver: its only pip in the GT
            // common tile goes to the buffer's MGTCLKOUT wire, which leads to
            // the fabric clock network.
            bool odiv2_drives_fabric = false;
            const bool odiv2_connected = odiv2 != nullptr;
            if (odiv2_connected) {
                for (auto &usr : odiv2->users) {
                    const bool is_fabric_clock_buffer = is_ibufds_gte2_fabric_buffer(ctx, usr.cell->type);
                    if (!is_fabric_clock_buffer)
                        log_error("IBUFDS_GTE2 instance %s output ODIV2 can only drive a %s, not %s\n",
                                  buf_cell->name.c_str(ctx), ibufds_gte2_fabric_buffer_list().c_str(),
                                  usr.cell->type.c_str(ctx));
                    odiv2_drives_fabric = true;
                }
            }
            // O reaches the fabric through that same MGTCLKOUT wire, so only
            // one of the two outputs can drive fabric clock buffers.  Vivado
            // leaves the second net unrouted (Route 35-54).
            const bool both_outputs_drive_fabric = has_bufg_direct && odiv2_drives_fabric;
            if (both_outputs_drive_fabric)
                log_error("IBUFDS_GTE2 instance %s drives fabric clock buffers from both O and ODIV2, but the "
                          "buffer has a single wire to the fabric (MGTCLKOUT); use one of the two outputs\n",
                          buf_cell->name.c_str(ctx));
            // The buffer is KEPT, not packed away.  constrain_ibufds_gt_site
            // has just bound it to a real IBUFDS_GTE2 site, and that site has
            // configuration of its own -- IN_USE, CLKCM_CFG, CLKRCV_TRST and
            // CLKSWING_CFG -- which fasm.cc emits by walking the bound cells.
            // Adding it to packed_cells deletes it before that walk, so the
            // reference-clock buffer was placed and then left switched off:
            // the transceiver got no reference clock, the PHY's MMCMs never
            // locked, and the board came up with a working CPU and a dead
            // Ethernet.  Nothing reported it, because every stage had done
            // what it was asked.
            if (gt_common) {
                constrain_gt(pad_cell, gt_common);
                continue;
            }
            if (has_gtxe2_channel_direct) {
                for (auto &usr : net->users) {
                    if (usr.cell->type.in(id_GTPE2_CHANNEL, id_GTXE2_CHANNEL))
                        constrain_gt(pad_cell, usr.cell);
                }
            }
            // With O open, ODIV2 is the output in use and was checked above.
            const bool drives_a_legal_consumer =
                    has_gtxe2_channel_direct || has_bufg_direct || (!o_connected && odiv2_drives_fabric);
            if (drives_a_legal_consumer) {
                continue;
            }
            log_error("IBUFDS_GTE2 instance %s output port must be connected to a GTPE2_COMMON, GTXE2_COMMON, "
                      "GTXE2_CHANNEL, or %s\n",
                      buf_cell->name.c_str(ctx), ibufds_gte2_fabric_buffer_list().c_str());
        }

        // This OBUF is integrated into the GTP/GTX channel pad and does not need placing
        if (buf_cell->type == id_OBUF) {
            NetInfo *net = buf_cell->getPort(id_I);
            bool driven_by_gt_channel =
                    net && net->driver.cell && net->driver.cell->type.in(id_GTPE2_CHANNEL, id_GTXE2_CHANNEL);
            if (driven_by_gt_channel) {
                packed_cells.insert(buf_cell->name);
                constrain_gt(pad_cell, net->driver.cell);
                continue;
            }
        }
        // This IBUF is integrated into the GTP/GTX channel pad and does not need placing
        if (buf_cell->type == id_IBUF) {
            NetInfo *net = buf_cell->getPort(id_O);
            bool feeds_only_a_gt_channel = net && net->users.entries() == 1 &&
                                           (*net->users.begin()).cell->type.in(id_GTPE2_CHANNEL, id_GTXE2_CHANNEL);
            if (feeds_only_a_gt_channel) {
                packed_cells.insert(buf_cell->name);
                constrain_gt(pad_cell, (*net->users.begin()).cell);
                continue;
            }
        }

        decompose_iob(buf_cell, true, str_or_default(iob.first->attrs, id_IOSTANDARD, ""));
        packed_cells.insert(buf_cell->name);
    }
    flush_cells();

    dict<IdString, XFormRule> hriobuf_rules, hpiobuf_rules;
    hriobuf_rules[id_OBUF].new_type = id_IOB33_OUTBUF;
    hriobuf_rules[id_OBUF].port_xform[id_I] = id_IN;
    hriobuf_rules[id_OBUF].port_xform[id_O] = id_OUT;
    hriobuf_rules[id_OBUF].port_xform[id_T] = id_TRI;
    hriobuf_rules[id_OBUFT] = XFormRule(hriobuf_rules[id_OBUF]);

    hriobuf_rules[id_IBUF].new_type = id_IOB33_INBUF_EN;
    hriobuf_rules[id_IBUF].port_xform[id_I] = id_PAD;
    hriobuf_rules[id_IBUF].port_xform[id_O] = id_OUT;
    hriobuf_rules[id_IBUF_INTERMDISABLE] = XFormRule(hriobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUF_IBUFDISABLE] = XFormRule(hriobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUFDS_INTERMDISABLE_INT] = XFormRule(hriobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUFDS_INTERMDISABLE_INT].port_xform[id_IB] = id_DIFFI_IN;
    hriobuf_rules[id_IBUFDS] = XFormRule(hriobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUFDS].port_xform[id_IB] = id_DIFFI_IN;
    // IBUFGDS: legacy clock-capable spelling of IBUFDS; on 7-series they are
    // the same primitive (UG953 documents IBUFGDS only as a Spartan-6-and-
    // earlier name, and Vivado still accepts it), so treat it as an alias.
    hriobuf_rules[id_IBUFGDS] = XFormRule(hriobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUFGDS].port_xform[id_IB] = id_DIFFI_IN;

    hpiobuf_rules[id_OBUF].new_type = id_IOB18_OUTBUF_DCIEN;
    hpiobuf_rules[id_OBUF].port_xform[id_I] = id_IN;
    hpiobuf_rules[id_OBUF].port_xform[id_O] = id_OUT;
    hpiobuf_rules[id_OBUF].port_xform[id_T] = id_TRI;
    hpiobuf_rules[id_OBUFT] = XFormRule(hpiobuf_rules[id_OBUF]);

    hpiobuf_rules[id_IBUF].new_type = id_IOB18_INBUF_DCIEN;
    hpiobuf_rules[id_IBUF].port_xform[id_I] = id_PAD;
    hpiobuf_rules[id_IBUF].port_xform[id_O] = id_OUT;
    hpiobuf_rules[id_IBUF_INTERMDISABLE] = XFormRule(hpiobuf_rules[id_IBUF]);
    hpiobuf_rules[id_IBUF_IBUFDISABLE] = XFormRule(hpiobuf_rules[id_IBUF]);
    hriobuf_rules[id_IBUFDS_INTERMDISABLE_INT] = XFormRule(hriobuf_rules[id_IBUF]);
    hpiobuf_rules[id_IBUFDS_INTERMDISABLE_INT].port_xform[id_IB] = id_DIFFI_IN;
    hpiobuf_rules[id_IBUFDS] = XFormRule(hpiobuf_rules[id_IBUF]);
    hpiobuf_rules[id_IBUFDS].port_xform[id_IB] = id_DIFFI_IN;
    hpiobuf_rules[id_IBUFGDS] = XFormRule(hpiobuf_rules[id_IBUF]);
    hpiobuf_rules[id_IBUFGDS].port_xform[id_IB] = id_DIFFI_IN;

    // An UltraScale+ bank's output buffer, of either kind of bank.
    dict<IdString, XFormRule> xcupiobuf_rules;
    xcupiobuf_rules[id_OBUF].new_type = id_IOB_OUTBUF;
    xcupiobuf_rules[id_OBUF].port_xform[id_T] = id_TRI;
    xcupiobuf_rules[id_OBUFT] = XFormRule(xcupiobuf_rules[id_OBUF]);

    // Special xform for OBUFx and IBUFx.
    dict<IdString, XFormRule> rules;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (!ci->attrs.count(id_BEL) && ci->bel == BelId())
            continue;
        bool is_io_buffer_cell = hriobuf_rules.count(ci->type) || hpiobuf_rules.count(ci->type);
        if (!is_io_buffer_cell)
            continue; // e.g. a GT channel bel
        std::string belname =
                ci->attrs.count(id_BEL) ? ci->attrs[id_BEL].as_string() : std::string(ctx->nameOfBel(ci->bel));
        size_t pos = belname.find(".");
        if (ci->bel != BelId() && ctx->getBelType(ci->bel) == id_IOB_OUTBUF)
            rules = xcupiobuf_rules;
        else if (belname.substr(pos + 1, 5) == "IOB18")
            rules = hpiobuf_rules;
        else if (belname.substr(pos + 1, 5) == "IOB33")
            rules = hriobuf_rules;
        else if (belname.substr(pos + 1, 3) == "PAD")
            continue; // GT pads (OPAD/IPAD): no IO-buffer decomposition (handled by GT clustering)
        else
            log_error("Unexpected IOBUF BEL %s\n", belname.c_str());
        if (rules.count(ci->type)) {
            xform_cell(rules, ci);
        }
    }

    dict<IdString, XFormRule> hrio_rules;
    hrio_rules[id_PAD].new_type = id_PAD;

    hrio_rules[id_INV].new_type = id_INVERTER;
    hrio_rules[id_INV].port_xform[id_I] = id_IN;
    hrio_rules[id_INV].port_xform[id_O] = id_OUT;

    hrio_rules[id_PS7].new_type = id_PS7_PS7;
    hrio_rules[id_PCIE_2_1].new_type = id_PCIE_2_1_PCIE_2_1;

    generic_xform(hrio_rules, true);

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        std::string type = ci->type.str(ctx);
        if (!boost::starts_with(type, "IOB33") && !boost::starts_with(type, "IOB18"))
            continue;
        if (!ci->attrs.count(id_X_IOB_SITE_TYPE))
            continue;
        type.replace(0, 5, ci->attrs.at(id_X_IOB_SITE_TYPE).as_string());
        ci->type = ctx->id(type);
    }

    // check all PAD cells for IOSTANDARD/DRIVE
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        std::string type = ci->type.str(ctx);
        if (type != "PAD")
            continue;
        check_valid_pad(ci, type);
    }
}

void XC7Packer::check_valid_pad(CellInfo *ci, std::string type)
{
    // GT pads (OPAD/IPAD sites) don't need IOSTANDARD constraints
    const std::string belname = ci->bel != BelId() ? ctx->nameOfBel(ci->bel) : str_or_default(ci->attrs, id_BEL);
    {
        bool is_gt_pad = boost::contains(belname, "OPAD") || boost::contains(belname, "IPAD");
        if (is_gt_pad)
            return;
    }
    auto iostandard_id = id_IOSTANDARD;
    auto iostandard_attr = ci->attrs.find(iostandard_id);
    if (iostandard_attr == ci->attrs.end())
        log_error("port %s has no IOSTANDARD property\n", ci->name.c_str(ctx));

    auto iostandard = iostandard_attr->second.as_string();
    if (!boost::starts_with(iostandard, "LVTTL") && !boost::starts_with(iostandard, "LVCMOS"))
        return;

    // no drive strength attribute: use default
    if (!ci->attrs.count(id_DRIVE))
        return;
    auto drive = int_or_default(ci->attrs, id_DRIVE, 0);

    // The cell type is "PAD" here, so the bank type comes from the site the pad
    // sits on.  Testing the type never matched and sent every pad down the
    // high-performance branch below.
    bool is_iob33 = boost::contains(belname, "IOB33");
    if (is_iob33) {
        if (drive == 4 || drive == 8 || drive == 12)
            return;
        if (iostandard != "LVCMOS12" && drive == 16)
            return;
        if ((iostandard == "LVCMOS18" || iostandard == "LVTTL") && drive == 24)
            return;
    } else { // IOB18
        if (drive == 2 || drive == 4 || drive == 6 || drive == 8)
            return;
        if (iostandard != "LVCMOS12" && (drive == 12 || drive == 16))
            return;
    }

    log_error("unsupported DRIVE strength %d for port %s\n", drive, ci->name.c_str(ctx));
}

// The IOB and IOI tiles of an IO column (LIOB*/RIOB*, LIOI*/RIOI*): the only
// tiles a walk from a pad to its IOLOGIC or IODELAY site needs.
static bool is_io_column_tile(const Context *ctx, int tile)
{
    const std::string type = ctx->get_tile_type(tile).str(ctx);
    return boost::starts_with(type, "LIO") || boost::starts_with(type, "RIO");
}

SiteIndex XC7Packer::get_ologic_site(BelId io_bel, const CellInfo *cell)
{
    BelId ibc_bel;
    if (boost::contains(uarch->bel_name_in_site(io_bel).str(ctx), "IOB18"))
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB18.OUTBUF_DCIEN"));
    else
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB33.OUTBUF"));
    NPNR_ASSERT(ibc_bel != BelId());

    // The site is in the IOI tile next to the pad: the walk stays in the IO
    // column and queues each wire once. Without these limits, a pad whose site
    // is not wired to it in the chipdb led the walk out through an IOLOGIC
    // route-through (OLOGIC D1 -> OQ) into the fabric, where it re-queued wires
    // until memory ran out; with a visited set alone it ended minutes later on
    // an OLOGIC of another bank.
    std::queue<WireId> visit;
    pool<WireId> queued;
    WireId start = ctx->getBelPinWire(ibc_bel, id_IN);
    visit.push(start);
    queued.insert(start);

    while (!visit.empty()) {
        WireId cursor = visit.front();
        visit.pop();
        for (auto bp : ctx->getWireBelPins(cursor)) {
            auto site = uarch->get_bel_site(bp.bel);
            if (boost::starts_with(uarch->get_site_name(site).str(ctx), "OLOGIC"))
                return site;
        }
        for (auto pip : ctx->getPipsUphill(cursor)) {
            WireId next = ctx->getPipSrcWire(pip);
            const bool already_queued = queued.count(next) > 0;
            if (already_queued)
                continue;
            queued.insert(next);
            const bool next_in_io_column = is_io_column_tile(ctx, next.tile);
            if (!next_in_io_column)
                continue;
            visit.push(next);
        }
    }
    log_error("%s '%s': no OLOGIC site is connected to the pad at site %s in this device's chipdb\n",
              cell->type.c_str(ctx), ctx->nameOf(cell), uarch->get_site_name(uarch->get_bel_site(io_bel)).c_str(ctx));
}

SiteIndex XC7Packer::get_ilogic_site(BelId io_bel, const CellInfo *cell)
{
    BelId ibc_bel;
    if (boost::contains(uarch->bel_name_in_site(io_bel).str(ctx), "IOB18"))
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB18.INBUF_DCIEN"));
    else
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB33.INBUF_EN"));

    NPNR_ASSERT(ibc_bel != BelId());

    // The walk stays in the IO column and queues each wire once, as in get_ologic_site().
    std::queue<WireId> visit;
    pool<WireId> queued;
    WireId start = ctx->getBelPinWire(ibc_bel, id_OUT);
    visit.push(start);
    queued.insert(start);

    while (!visit.empty()) {
        WireId cursor = visit.front();
        visit.pop();
        for (auto bp : ctx->getWireBelPins(cursor)) {
            auto site = uarch->get_bel_site(bp.bel);
            if (boost::starts_with(uarch->get_site_name(site).str(ctx), "ILOGIC"))
                return site;
        }
        for (auto pip : ctx->getPipsDownhill(cursor)) {
            WireId next = ctx->getPipDstWire(pip);
            const bool already_queued = queued.count(next) > 0;
            if (already_queued)
                continue;
            queued.insert(next);
            const bool next_in_io_column = is_io_column_tile(ctx, next.tile);
            if (!next_in_io_column)
                continue;
            visit.push(next);
        }
    }
    log_error("%s '%s': no ILOGIC site is connected to the pad at site %s in this device's chipdb\n",
              cell->type.c_str(ctx), ctx->nameOf(cell), uarch->get_site_name(uarch->get_bel_site(io_bel)).c_str(ctx));
}

SiteIndex XC7Packer::get_idelay_site(BelId io_bel, const CellInfo *cell)
{
    BelId ibc_bel;
    if (boost::contains(uarch->bel_name_in_site(io_bel).str(ctx), "IOB18"))
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB18.INBUF_DCIEN"));
    else
        ibc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB33.INBUF_EN"));

    NPNR_ASSERT(ibc_bel != BelId());

    // The walk stays in the IO column and queues each wire once, as in get_ologic_site().
    std::queue<WireId> visit;
    pool<WireId> queued;
    WireId start = ctx->getBelPinWire(ibc_bel, id_OUT);
    visit.push(start);
    queued.insert(start);

    while (!visit.empty()) {
        WireId cursor = visit.front();
        visit.pop();
        for (auto bp : ctx->getWireBelPins(cursor)) {
            auto site = uarch->get_bel_site(bp.bel);
            if (boost::starts_with(uarch->get_site_name(site).str(ctx), "IDELAY"))
                return site;
        }
        for (auto pip : ctx->getPipsDownhill(cursor)) {
            WireId next = ctx->getPipDstWire(pip);
            const bool already_queued = queued.count(next) > 0;
            if (already_queued)
                continue;
            queued.insert(next);
            const bool next_in_io_column = is_io_column_tile(ctx, next.tile);
            if (!next_in_io_column)
                continue;
            visit.push(next);
        }
    }
    log_error("%s '%s': no IDELAY site is connected to the pad at site %s in this device's chipdb\n",
              cell->type.c_str(ctx), ctx->nameOf(cell), uarch->get_site_name(uarch->get_bel_site(io_bel)).c_str(ctx));
}

SiteIndex XC7Packer::get_odelay_site(BelId io_bel, const CellInfo *cell)
{
    BelId obc_bel;
    if (boost::contains(uarch->bel_name_in_site(io_bel).str(ctx), "IOB18"))
        obc_bel = uarch->get_site_bel(uarch->get_bel_site(io_bel), ctx->id("IOB18.OUTBUF_DCIEN"));
    else
        log_error("BEL %s is located on a high range bank. High range banks do not have ODELAY\n",
                  ctx->nameOfBel(io_bel));

    // The walk stays in the IO column and queues each wire once, as in get_ologic_site().
    std::queue<WireId> visit;
    pool<WireId> queued;
    WireId start = ctx->getBelPinWire(obc_bel, id_IN);
    visit.push(start);
    queued.insert(start);

    while (!visit.empty()) {
        WireId cursor = visit.front();
        visit.pop();
        for (auto bp : ctx->getWireBelPins(cursor)) {
            auto site = uarch->get_bel_site(bp.bel);
            if (boost::starts_with(uarch->get_site_name(site).str(ctx), "ODELAY"))
                return site;
        }
        for (auto pip : ctx->getPipsUphill(cursor)) {
            WireId next = ctx->getPipSrcWire(pip);
            const bool already_queued = queued.count(next) > 0;
            if (already_queued)
                continue;
            queued.insert(next);
            const bool next_in_io_column = is_io_column_tile(ctx, next.tile);
            if (!next_in_io_column)
                continue;
            visit.push(next);
        }
    }
    log_error("%s '%s': no ODELAY site is connected to the pad at site %s in this device's chipdb\n",
              cell->type.c_str(ctx), ctx->nameOf(cell), uarch->get_site_name(uarch->get_bel_site(io_bel)).c_str(ctx));
}

SiteIndex XC7Packer::get_ioctrl_site(BelId io_bel)
{
    int hclk_tile = uarch->hclk_for_iob(io_bel);
    const auto &extra_data = uarch->tile_extra_data(hclk_tile);

    for (int site = 0; site < extra_data->sites.ssize(); site++) {
        auto &site_data = extra_data->sites[site];
        if (boost::starts_with(IdString(site_data.name_prefix).str(ctx), "IDELAYCTRL"))
            return SiteIndex(hclk_tile, site);
    }

    NPNR_ASSERT_FALSE("failed to find IOCTRL");
}

void XC7Packer::fold_inverter(CellInfo *cell, std::string port)
{
    IdString p = ctx->id(port);
    NetInfo *net = cell->getPort(p);
    if (!net)
        return;
    CellInfo *drv = net->driver.cell;
    if (!drv)
        return;
    // The folded inverter toggles the pin's inversion, so that one already
    // requested with IS_<port>_INVERTED cancels it.
    if (drv->type == id_LUT1 && int_or_default(drv->params, id_INIT, 0) == 1) {
        IdString inverted = ctx->idf("IS_%s_INVERTED", port.c_str());
        cell->disconnectPort(p);
        NetInfo *preinv = drv->getPort(id_I0);
        cell->connectPort(p, preinv);
        cell->params[inverted] = int_or_default(cell->params, inverted, 0) ? 0 : 1;
        if (net->users.empty())
            packed_cells.insert(drv->name);
    } else if (drv->type == id_INV) {
        IdString inverted = ctx->idf("IS_%s_INVERTED", port.c_str());
        cell->disconnectPort(p);
        NetInfo *preinv = drv->getPort(id_I);
        cell->connectPort(p, preinv);
        cell->params[inverted] = int_or_default(cell->params, inverted, 0) ? 0 : 1;
        if (net->users.empty())
            packed_cells.insert(drv->name);
    }
}

// The E1 DDR registers use the SERDES BELs without a divided clock.
// Normalize all of them before following any delay or pad connections.
static void pack_xcup_ddr(XC7Packer &packer)
{
    Context *ctx = packer.ctx;
    std::vector<CellInfo *> regs;
    for (auto &cell : ctx->cells)
        if (cell.second->type.in(id_IDDRE1, id_ODDRE1))
            regs.push_back(cell.second.get());
    for (auto *ci : regs) {
        ci->attrs[id_X_ORIG_TYPE] = ci->type.str(ctx);
        packer.fold_inverter(ci, "C");
        ci->renamePort(id_C, id_CLK);
        ci->params[id_IS_CLK_INVERTED] = int_or_default(ci->params, id_IS_C_INVERTED, 0);
        ci->params[id_DATA_WIDTH] = 8;
        if (ci->type == id_IDDRE1) {
            const auto edge = str_or_default(ci->params, id_DDR_CLK_EDGE, "OPPOSITE_EDGE");
            if (edge != "OPPOSITE_EDGE" && edge != "SAME_EDGE" && edge != "SAME_EDGE_PIPELINED")
                log_error("Invalid DDR_CLK_EDGE on '%s'.\n", ctx->nameOf(ci));
            packer.fold_inverter(ci, "CB");
            ci->renamePort(id_CB, id_CLK_B);
            ci->renamePort(id_R, id_RST);
            ci->renamePort(id_Q1, id_Q0);
            ci->renamePort(id_Q2, id_Q1);
            ci->params[ctx->id("IS_CLK_B_INVERTED")] = int_or_default(ci->params, ctx->id("IS_CB_INVERTED"), 0);
            ci->params[ctx->id("IDDR_MODE")] = std::string("TRUE");
            ci->type = id_ISERDESE3;
        } else {
            // ODDR mode samples the first bit of each four-bit half.
            for (IdString pin : {id_D1, id_D2}) {
                if (!int_or_default(ci->params, ctx->idf("IS_%s_INVERTED", pin.c_str(ctx)), 0))
                    continue;
                NetInfo *inv = packer.invert_net(ci->getPort(pin));
                ci->disconnectPort(pin);
                ci->connectPort(pin, inv);
            }
            ci->renamePort(id_SR, id_RST);
            ci->renamePort(id_Q, id_OQ);
            ci->renamePort(id_D1, ctx->id("D0"));
            ci->renamePort(id_D2, id_D4);
            ci->params[id_INIT] = int_or_default(ci->params, ctx->id("SRVAL"), 0);
            ci->params[id_ODDR_MODE] = std::string("TRUE");
            ci->params[id_OSERDES_T_BYPASS] = std::string("TRUE");
            ci->type = id_OSERDESE3;
        }
    }
    packer.flush_cells();
}

// The forward and return wires form a single dedicated chain. IDELAY
// feeds ODELAY in the same site, ODELAY feeds the preceding site's
// IDELAY. Neither connection can leave the 13-slice byte.
static void pack_xcup_delay_cascades(Context *ctx, const std::vector<CellInfo *> &masters, pool<IdString> &slaves)
{
    const IdString cascade = ctx->id("CASCADE");
    const IdString out = ctx->id("CASC_OUT"), in = ctx->id("CASC_IN"), ret = ctx->id("CASC_RETURN");
    for (CellInfo *master : masters) {
        if (!master->attrs.count(id_LOC))
            log_error("Fabric-driven cascade master '%s' needs a BITSLICE_RX_TX LOC.\n", ctx->nameOf(master));
        const auto loc = master->attrs.at(id_LOC).as_string();
        const std::string prefix = "BITSLICE_RX_TX_X0Y";
        if (!boost::starts_with(loc, prefix) || loc.size() == prefix.size() ||
            loc.find_first_not_of("0123456789", prefix.size()) != std::string::npos)
            log_error("Invalid cascade master LOC '%s' on '%s'.\n", loc.c_str(), ctx->nameOf(master));
        int y = std::stoi(loc.substr(prefix.size()));
        CellInfo *stage = master;
        while (true) {
            NetInfo *fwd = stage->getPort(out);
            if (!fwd || fwd->users.entries() != 1)
                log_error("CASC_OUT on '%s' must drive a single delay slave.\n", ctx->nameOf(stage));
            auto &sink = *fwd->users.begin();
            auto *next = sink.cell;
            bool tx = stage->type == id_ODELAYE3;
            if (sink.port != in || next->type != (tx ? id_IDELAYE3 : id_ODELAYE3) || !slaves.erase(next->name))
                log_error("CASC_OUT on '%s' must drive %s.CASC_IN in slave mode.\n", ctx->nameOf(stage),
                          tx ? "IDELAYE3" : "ODELAYE3");
            auto *back = next->getPort(id_DATAOUT);
            if (!back || back->users.entries() != 1 || back != stage->getPort(ret))
                log_error("DATAOUT on '%s' must return exclusively to CASC_RETURN on '%s'.\n", ctx->nameOf(next),
                          ctx->nameOf(stage));
            if (tx) {
                if (y % 13 == 0)
                    log_error("Delay cascade from '%s' crosses a byte boundary at '%s'.\n", ctx->nameOf(master),
                              ctx->nameOf(stage));
                --y;
            }
            const auto required = prefix + std::to_string(y);
            if (next->attrs.count(id_LOC) && next->attrs.at(id_LOC).as_string() != required)
                log_error("Delay cascade requires '%s' at %s.\n", ctx->nameOf(next), required.c_str());
            next->attrs[id_LOC] = required;
            if (next->type == id_ODELAYE3) {
                // A slave consumes the TX datapath even though its input
                // comes from the IDELAY cascade instead of ODATAIN.
                auto *os = ctx->createCell(ctx->idf("%s$OSERDES_BYPASS", ctx->nameOf(next)), id_OSERDESE3);
                os->attrs[ctx->id("X_OSERDES_BYPASS")] = 1;
                os->attrs[id_LOC] = required;
            }
            if (str_or_default(next->params, cascade, "NONE") == "SLAVE_END")
                break;
            stage = next;
        }
    }
    if (!slaves.empty())
        log_error("Delay slave '%s' has no cascade master.\n", slaves.begin()->c_str(ctx));
}

// Check the common component and native delay attributes. Return the
// normalized reference frequency for TIME, or an empty string for COUNT.
static std::string check_xcup_delay(Context *ctx, CellInfo *ci, const std::string &prefix = "")
{
    auto fmt = str_or_default(ci->params, ctx->id(prefix + "DELAY_FORMAT"), "TIME");
    if (fmt != "COUNT" && fmt != "TIME")
        log_error("Invalid DELAY_FORMAT on '%s'.\n", ctx->nameOf(ci));
    auto mode = str_or_default(ci->params, ctx->id(prefix + "DELAY_TYPE"), "FIXED");
    if (mode != "FIXED" && mode != "VARIABLE" && mode != "VAR_LOAD")
        log_error("Invalid DELAY_TYPE on '%s'.\n", ctx->nameOf(ci));
    auto update = str_or_default(ci->params, ctx->id(prefix + "UPDATE_MODE"), "ASYNC");
    if (update != "ASYNC" && update != "SYNC" && update != "MANUAL")
        log_error("Invalid UPDATE_MODE on '%s'.\n", ctx->nameOf(ci));
    int val = int_or_default(ci->params, ctx->id(prefix + "DELAY_VALUE"), 0);
    if (fmt == "COUNT") {
        if (val < 0 || val > 511)
            log_error("DELAY_VALUE on '%s' must be in 0..511.\n", ctx->nameOf(ci));
    } else {
        double refclk = 300.0;
        auto it = ci->params.find(ctx->id(prefix + "REFCLK_FREQUENCY"));
        if (it != ci->params.end()) {
            if (it->second.is_string) {
                try {
                    const auto &s = it->second.as_string();
                    size_t end;
                    refclk = std::stod(s, &end);
                    if (end != s.size())
                        refclk = -1.0;
                } catch (...) {
                    refclk = -1.0;
                }
            } else {
                refclk = double(it->second.as_int64());
            }
        }
        if (!std::isfinite(refclk) || refclk < 300.0 || refclk > 800.0)
            log_error("TIME-mode REFCLK_FREQUENCY on '%s' must be in 300..800 MHz.\n", ctx->nameOf(ci));
        if (val < 0 || val > 1100)
            log_error("TIME-mode DELAY_VALUE on '%s' must be in 0..1100 ps.\n", ctx->nameOf(ci));
        auto freq = stringf("%.6f", refclk);
        ci->params[ctx->id(prefix + "REFCLK_FREQUENCY")] = freq;
        return freq;
    }
    return {};
}

// The four lane control buses (two on the tristate slice) are fixed
// connections. Check the logical bits even where there is no physical pin.
static void absorb_xcup_control_bus(Context *ctx, CellInfo *slice, CellInfo *ctrl, const std::string &side,
                                    const std::string &suffix)
{
    for (bool input : {true, false}) {
        for (int bit = 0; bit < 40; ++bit) {
            IdString tp = ctx->idf("%sBIT_CTRL_%s[%d]", side.c_str(), input ? "IN" : "OUT", bit);
            IdString cp = ctx->idf("%sBIT_CTRL_%s%s[%d]", side.empty() ? "TX_" : side.c_str(),
                                   input ? "OUT" : "IN", suffix.c_str(), bit);
            NetInfo *n = slice->getPort(tp);
            if (!n || ctrl->getPort(cp) != n || n->users.entries() != 1 ||
                n->driver.cell != (input ? ctrl : slice) || n->driver.port != (input ? cp : tp))
                log_error("Expected exclusive connection between %s.%s and %s.%s.\n", ctx->nameOf(slice),
                          tp.c_str(ctx), ctx->nameOf(ctrl), cp.c_str(ctx));
            IdString name = n->name;
            slice->disconnectPort(tp);
            ctrl->disconnectPort(cp);
            ctx->nets.erase(name);
        }
    }
}

static void check_xcup_native_mode(Context *ctx, CellInfo *slice, CellInfo *ctrl)
{
    const bool both = slice->type == id_RXTX_BITSLICE;
    auto div = str_or_default(ctrl->params, ctx->id("DIV_MODE"), "DIV2");
    auto check_side = [&](const std::string &prefix) {
        int width = int_or_default(slice->params, ctx->id(prefix + "DATA_WIDTH"), 8);
        if (!((width == 8 && div == "DIV4") || (width == 4 && div == "DIV2")))
            log_error("Native bit slice '%s' requires DATA_WIDTH=8 with DIV4 or DATA_WIDTH=4 with DIV2.\n",
                      ctx->nameOf(slice));
        check_xcup_delay(ctx, slice, prefix);
        auto *clk = slice->getPort(ctx->id(prefix + "CLK"));
        if (!clk || clk->constant_value != IdString())
            log_error("Native bit slice '%s' needs a live %sCLK.\n", ctx->nameOf(slice), prefix.c_str());
    };
    auto require = [&](const char *name, const char *def, const char *value) {
        if (str_or_default(slice->params, ctx->id(name), def) != value)
            log_error("Native bit slice '%s' requires %s=%s.\n", ctx->nameOf(slice), name, value);
    };
    if (slice->type != id_RX_BITSLICE) {
        check_side(both ? "TX_" : "");
        require("ENABLE_PRE_EMPHASIS", "FALSE", "FALSE");
        require("NATIVE_ODELAY_BYPASS", "FALSE", "FALSE");
        require(both ? "TX_OUTPUT_PHASE_90" : "OUTPUT_PHASE_90", "FALSE", "FALSE");
    }
    if (slice->type.in(id_RX_BITSLICE, id_RXTX_BITSLICE)) {
        check_side(both ? "RX_" : "");
        require(both ? "RX_DATA_TYPE" : "DATA_TYPE", "DATA", "DATA");
        auto sync = str_or_default(slice->params, ctx->id("FIFO_SYNC_MODE"), "FALSE");
        if (sync != "TRUE" && sync != "FALSE")
            log_error("Invalid FIFO_SYNC_MODE on '%s'.\n", ctx->nameOf(slice));
        if (!both) {
            require("UPDATE_MODE_EXT", "ASYNC", "ASYNC");
            if (int_or_default(slice->params, ctx->id("DELAY_VALUE_EXT"), 0) != 0)
                log_error("RX_BITSLICE '%s' requires DELAY_VALUE_EXT=0 without cascade.\n", ctx->nameOf(slice));
        }
        require(both ? "LOOPBACK" : "CASCADE", "FALSE", "FALSE");
        auto *rdclk = slice->getPort(ctx->id("FIFO_RD_CLK"));
        if (!rdclk || rdclk->constant_value != IdString())
            log_error("Native bit slice '%s' needs a live FIFO_RD_CLK.\n", ctx->nameOf(slice));
    }

    if (both) {
        // AVAL-180 and AVAL-159. Only COUNT allows independent delay values.
        auto rx = str_or_default(slice->params, ctx->id("RX_DELAY_FORMAT"), "TIME");
        auto tx = str_or_default(slice->params, ctx->id("TX_DELAY_FORMAT"), "TIME");
        if (rx != tx)
            log_error("RXTX_BITSLICE '%s' requires matching RX and TX delay formats.\n", ctx->nameOf(slice));
        if (rx == "TIME" && int_or_default(slice->params, ctx->id("RX_DELAY_VALUE"), 0) !=
                                    int_or_default(slice->params, ctx->id("TX_DELAY_VALUE"), 0))
            log_error("RXTX_BITSLICE '%s' requires matching RX and TX TIME delay values.\n", ctx->nameOf(slice));
    }
}

static void pack_xcup_native_bitslice(Context *ctx, CellInfo *slice)
{
    const auto &loc = slice->attrs.at(id_LOC).as_string();
    int y = std::stoi(loc.substr(loc.rfind('Y') + 1));
    int nibble = 2 * (y / 13) + (y % 13 >= 6);
    int lane = y % 13 - (nibble % 2) * 6;
    auto *seed = slice->getPort(ctx->id("TX_BIT_CTRL_IN[0]"));
    CellInfo *ctrl = seed ? seed->driver.cell : nullptr;
    if (!ctrl || ctrl->type != ctx->id("BITSLICE_CONTROL"))
        log_error("Native bit slice '%s' needs a BITSLICE_CONTROL.\n", ctx->nameOf(slice));
    std::string required = "BITSLICE_CONTROL_X0Y" + std::to_string(nibble);
    if (ctrl->attrs.count(id_LOC) && ctrl->attrs.at(id_LOC).as_string() != required)
        log_error("Native bit slice '%s' requires controller '%s' at %s.\n", ctx->nameOf(slice), ctx->nameOf(ctrl),
                  required.c_str());
    ctrl->attrs[id_LOC] = required;
    ctrl->attrs[ctx->id("X_NATIVE_CONTROL")] = nibble;

    check_xcup_native_mode(ctx, slice, ctrl);
    for (auto side : {"RX_", "TX_"})
        absorb_xcup_control_bus(ctx, slice, ctrl, side, std::to_string(lane));
    if (slice->type == id_RX_BITSLICE)
        return;

    auto mode = str_or_default(slice->params, ctx->id("TBYTE_CTL"), "TBYTE_IN");
    NetInfo *byte = slice->getPort(ctx->id("TBYTE_IN"));
    if (mode == "T") {
        if (byte && byte->constant_value == IdString())
            log_error("Unexpected TBYTE_IN on '%s' in T mode.\n", ctx->nameOf(slice));
        return;
    }
    CellInfo *tri = byte ? byte->driver.cell : nullptr;
    if (mode != "TBYTE_IN" || !tri || tri->type != id_TX_BITSLICE_TRI || byte->driver.port != ctx->id("TRI_OUT"))
        log_error("Native transmitter '%s' requires TBYTE_CTL=T or a TX_BITSLICE_TRI driver.\n", ctx->nameOf(slice));
    auto *bus = tri->getPort(ctx->id("BIT_CTRL_IN[0]"));
    if (!bus || bus->driver.cell != ctrl)
        log_error("Native transmitter '%s' and its tristate driver must share a controller.\n", ctx->nameOf(slice));
}

static void pack_xcup_tristate(Context *ctx, CellInfo *tri)
{
    auto *net = tri->getPort(ctx->id("BIT_CTRL_IN[0]"));
    auto *ctrl = net ? net->driver.cell : nullptr;
    if (!ctrl || ctrl->type != ctx->id("BITSLICE_CONTROL") || !ctrl->attrs.count(ctx->id("X_NATIVE_CONTROL")))
        log_error("TX_BITSLICE_TRI '%s' requires an active native controller.\n", ctx->nameOf(tri));
    auto *output = tri->getPort(ctx->id("TRI_OUT"));
    if (!output || output->users.empty())
        log_error("TX_BITSLICE_TRI '%s' requires at least one transmitter.\n", ctx->nameOf(tri));
    for (auto &user : output->users)
        if (!user.cell->type.in(id_TX_BITSLICE, id_RXTX_BITSLICE) || user.port != ctx->id("TBYTE_IN"))
            log_error("TX_BITSLICE_TRI '%s' must drive only TBYTE_IN pins.\n", ctx->nameOf(tri));
    int n = ctrl->attrs.at(ctx->id("X_NATIVE_CONTROL")).as_int64();
    std::string loc = "BITSLICE_TX_X0Y" + std::to_string(n);
    if (tri->attrs.count(id_LOC) && tri->attrs.at(id_LOC).as_string() != loc)
        log_error("TX_BITSLICE_TRI '%s' requires %s.\n", ctx->nameOf(tri), loc.c_str());
    tri->attrs[id_LOC] = loc;
    check_xcup_native_mode(ctx, tri, ctrl);
    absorb_xcup_control_bus(ctx, tri, ctrl, "", "_TRI");
    tri->type = ctx->id("TRISTATE_TX_BITSLICE");
}

static void pack_xcup_native_control(Context *ctx, CellInfo *ctrl)
{
    if (!ctrl->attrs.count(ctx->id("X_NATIVE_CONTROL")))
        log_error("BITSLICE_CONTROL '%s' has no associated native bit slice.\n", ctx->nameOf(ctrl));
    for (auto &p : ctrl->ports)
        if (p.second.net && p.first.str(ctx).find("BIT_CTRL_") != std::string::npos)
            log_error("Unpaired native control bus on %s.%s.\n", ctx->nameOf(ctrl), p.first.c_str(ctx));
    auto *clk = ctrl->getPort(ctx->id("PLL_CLK"));
    auto *pll = clk ? clk->driver.cell : nullptr;
    if (!pll || pll->type != id_PLL_PLL_TOP || clk->driver.port != ctx->id("CLKOUTPHY") ||
        str_or_default(pll->params, ctx->id("CLKOUTPHY_MODE"), "VCO_2X") != "VCO_2X")
        log_error("BITSLICE_CONTROL '%s' needs PLLE4.CLKOUTPHY in VCO_2X mode.\n", ctx->nameOf(ctrl));
    auto *riu = ctrl->getPort(ctx->id("RIU_CLK"));
    if (!riu || riu->constant_value != IdString())
        log_error("BITSLICE_CONTROL '%s' needs a live RIU_CLK.\n", ctx->nameOf(ctrl));
    auto require = [&](const char *name, const char *value) {
        if (str_or_default(ctrl->params, ctx->id(name), value) != value)
            log_error("BITSLICE_CONTROL '%s' requires %s=%s.\n", ctx->nameOf(ctrl), name, value);
    };
    require("CTRL_CLK", "EXTERNAL");
    require("REFCLK_SRC", "PLLCLK");
    require("EN_CLK_TO_EXT_NORTH", "DISABLE");
    require("EN_CLK_TO_EXT_SOUTH", "DISABLE");
    require("EN_OTHER_NCLK", "FALSE");
    require("EN_OTHER_PCLK", "FALSE");
    require("SERIAL_MODE", "FALSE");
    int rounding = int_or_default(ctrl->params, ctx->id("ROUNDING_FACTOR"), 16);
    if (rounding < 2 || rounding > 128 || (rounding & (rounding - 1)))
        log_error("Invalid ROUNDING_FACTOR on '%s'.\n", ctx->nameOf(ctrl));
    if (int_or_default(ctrl->params, ctx->id("READ_IDLE_COUNT"), 0) != 0)
        log_error("Unsupported READ_IDLE_COUNT on '%s'.\n", ctx->nameOf(ctrl));
    ctrl->type = id_BITSLICE_CONTROL_BEL;
}

// The HPIO pad and its component-mode bit slice have matching X/Y
// coordinates. Propagate that constraint across the dedicated data wires.
static void pack_xcup_iologic(XC7Packer &packer)
{
    Context *ctx = packer.ctx;
    XilinxImpl *uarch = packer.uarch;
    auto constrain = [&](CellInfo *ci, CellInfo *io) {
        if (!io || io->bel == BelId() || !boost::starts_with(ctx->get_tile_type(io->bel.tile).str(ctx), "HPIO"))
            log_error("'%s' requires a placed HPIO buffer.\n", ctx->nameOf(ci));
        auto site = uarch->get_site_name(uarch->get_bel_site(io->bel)).str(ctx);
        std::string loc = "BITSLICE_RX_TX" + site.substr(site.rfind("_X"));
        if (ci->attrs.count(id_LOC) && ci->attrs.at(id_LOC).as_string() != loc)
            log_error("LOC on '%s' conflicts with %s, which requires %s.\n", ctx->nameOf(ci), site.c_str(), loc.c_str());
        ci->attrs[id_LOC] = loc;
    };
    auto driver = [](NetInfo *n) -> CellInfo * { return n ? n->driver.cell : nullptr; };
    auto bus = [&](CellInfo *ci, const char *name, int width) {
        for (int i = 0; i < width; ++i) {
            IdString p = ctx->idf("%s[%d]", name, i);
            if (ci->ports.count(p))
                ci->renamePort(p, ctx->idf("%s%d", name, i));
        }
    };
    std::vector<CellInfo *> native_controls, tristates;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type.in(id_TX_BITSLICE, id_RX_BITSLICE, id_RXTX_BITSLICE)) {
            const bool both = ci->type == id_RXTX_BITSLICE;
            if (ci->type != id_TX_BITSLICE) {
                auto *input = driver(ci->getPort(ctx->id("DATAIN")));
                if (!input || input->type != id_IOB_IBUFCTRL)
                    log_error("Native receiver '%s' needs an HPIO input buffer.\n", ctx->nameOf(ci));
                constrain(ci, input);
                bus(ci, "Q", 8);
                bus(ci, both ? "RX_CNTVALUEIN" : "CNTVALUEIN", 9);
                bus(ci, both ? "RX_CNTVALUEOUT" : "CNTVALUEOUT", 9);
            }
            if (ci->type != id_RX_BITSLICE) {
                auto *data = ci->getPort(id_O);
                if (!data || data->users.entries() != 1 || (*data->users.begin()).cell->type != id_IOB_OUTBUF ||
                    (*data->users.begin()).port != id_I)
                    log_error("Native transmitter '%s' needs a single HPIO output buffer.\n", ctx->nameOf(ci));
                auto *out = (*data->users.begin()).cell;
                constrain(ci, out);
                bool tbyte = str_or_default(ci->params, ctx->id("TBYTE_CTL"), "TBYTE_IN") == "TBYTE_IN";
                auto *tristate = ci->getPort(id_T_OUT);
                if ((both || tbyte || tristate) &&
                    (!tristate || tristate != out->getPort(id_TRI) || tristate->users.entries() != 1))
                    log_error("Native transmitter '%s' requires T_OUT to drive the same buffer as O.\n", ctx->nameOf(ci));
                bus(ci, "D", 8);
                bus(ci, both ? "TX_CNTVALUEIN" : "CNTVALUEIN", 9);
                bus(ci, both ? "TX_CNTVALUEOUT" : "CNTVALUEOUT", 9);
            }
            pack_xcup_native_bitslice(ctx, ci);
        } else if (ci->type == ctx->id("BITSLICE_CONTROL")) {
            native_controls.push_back(ci);
        } else if (ci->type == id_TX_BITSLICE_TRI) {
            tristates.push_back(ci);
        }
    }
    for (auto *tri : tristates) {
        pack_xcup_tristate(ctx, tri);
        bus(tri, "CNTVALUEIN", 9);
        bus(tri, "CNTVALUEOUT", 9);
    }
    dict<int, CellInfo *> nibbles;
    for (auto *ctrl : native_controls) {
        pack_xcup_native_control(ctx, ctrl);
        int n = ctrl->attrs.at(ctx->id("X_NATIVE_CONTROL")).as_int64();
        if (nibbles.count(n))
            log_error("Multiple native controllers in nibble %d.\n", n);
        nibbles[n] = ctrl;
        bus(ctrl, "RIU_ADDR", 6);
        bus(ctrl, "RIU_RD_DATA", 16);
        bus(ctrl, "RIU_WR_DATA", 16);
        bus(ctrl, "TBYTE_IN", 4);
    }
    // One RIU write interface per byte. The lower nibble takes these
    // fixed wires from the upper nibble. Route the shared sink only once
    // so GND replication cannot assign different drivers to that wire.
    for (auto &entry : nibbles) {
        if ((entry.first & 1) || !nibbles.count(entry.first + 1))
            continue;
        auto *lower = entry.second, *upper = nibbles.at(entry.first + 1);
        for (auto &port : lower->ports) {
            const auto &name = port.first.str(ctx);
            if (!boost::starts_with(name, "RIU_ADDR") && !boost::starts_with(name, "RIU_WR_"))
                continue;
            auto *net = upper->getPort(port.first);
            if (!port.second.net || !net)
                continue;
            if (net != port.second.net)
                log_error("Native controllers '%s' and '%s' must share %s.\n", ctx->nameOf(lower), ctx->nameOf(upper),
                          name.c_str());
            lower->disconnectPort(port.first);
        }
    }
    // The D input of ISERDES is physically the output of IDELAY. Even
    // a direct pad connection reserves that path in bypass mode.
    std::vector<CellInfo *> direct_rx;
    // Likewise, fabric data into ODELAY passes through OSERDES in bypass mode.
    std::vector<CellInfo *> direct_tx;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_ISERDESE3) {
            CellInfo *io = driver(ci->getPort(id_D));
            if (io && io->type == id_IOB_IBUFCTRL)
                direct_rx.push_back(ci);
        } else if (ci->type == id_ODELAYE3) {
            auto cascade = str_or_default(ci->params, ctx->id("CASCADE"), "NONE");
            if (cascade == "SLAVE_MIDDLE" || cascade == "SLAVE_END")
                continue;
            NetInfo *odin = ci->getPort(id_ODATAIN);
            CellInfo *src = driver(odin);
            if (odin && (!src || src->type != id_OSERDESE3 || odin->driver.port != id_OQ))
                direct_tx.push_back(ci);
        }
    }
    for (auto *ci : direct_rx) {
        auto *delay = ctx->createCell(ctx->idf("%s$IDELAY_BYPASS", ctx->nameOf(ci)), id_IDELAYE3);
        delay->attrs[ctx->id("X_IDELAY_BYPASS")] = 1;
        delay->params[ctx->id("DELAY_FORMAT")] = std::string("COUNT");
        ci->movePortTo(id_D, delay, id_IDATAIN);
        auto *data = ctx->createNet(ctx->idf("%s$DATAOUT", ctx->nameOf(delay)));
        delay->addOutput(id_DATAOUT);
        delay->connectPort(id_DATAOUT, data);
        ci->connectPort(id_D, data);
    }
    for (auto *ci : direct_tx) {
        auto *os = ctx->createCell(ctx->idf("%s$OSERDES_BYPASS", ctx->nameOf(ci)), id_OSERDESE3);
        os->attrs[ctx->id("X_OSERDES_BYPASS")] = 1;
        ci->movePortTo(id_ODATAIN, os, ctx->id("D0"));
        auto *oq = ctx->createNet(ctx->idf("%s$OQ", ctx->nameOf(os)));
        os->addOutput(id_OQ);
        os->connectPort(id_OQ, oq);
        ci->connectPort(id_ODATAIN, oq);
    }
    std::vector<CellInfo *> cascade_masters;
    pool<IdString> cascade_slaves;
    pool<IdString> receiver_delays;
    std::vector<CellInfo *> time_delays;
    std::string time_refclk;
    std::vector<CellInfo *> idelayctrls;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_IDELAYCTRL) {
            idelayctrls.push_back(ci);
            continue;
        }
        if (!ci->type.in(id_IDELAYE3, id_ODELAYE3, id_ISERDESE3, id_OSERDESE3))
            continue;
        if (ci->attrs.count(ctx->id("X_OSERDES_BYPASS")))
            continue;
        if (ci->type.in(id_IDELAYE3, id_ODELAYE3)) {
            auto loopback = str_or_default(ci->params, ctx->id("LOOPBACK"), "FALSE");
            if (ci->type == id_IDELAYE3) {
                if (loopback != "FALSE" && loopback != "TRUE")
                    log_error("Invalid LOOPBACK on '%s'.\n", ctx->nameOf(ci));
            } else if (loopback != "FALSE") {
                log_error("LOOPBACK is unsupported on '%s'.\n", ctx->nameOf(ci));
            }
            auto freq = check_xcup_delay(ctx, ci);
            auto mode = str_or_default(ci->params, ctx->id("DELAY_TYPE"), "FIXED");
            // CLK has no fabric tie-off route. Vivado leaves it unused on
            // static delays and implements constant-low RST as inverted VCC.
            NetInfo *clk = ci->getPort(id_CLK);
            if (mode == "FIXED" && clk && clk->constant_value != IdString())
                ci->disconnectPort(id_CLK);
            NetInfo *rst = ci->getPort(id_RST);
            if (rst && rst->constant_value == id_GND) {
                ci->disconnectPort(id_RST);
                packer.tie_port(ci, "RST", true);
                ci->params[id_IS_RST_INVERTED] = !int_or_default(ci->params, id_IS_RST_INVERTED, 0);
            }
            if (!freq.empty()) {
                // All replicated IDELAYCTRLs use the same physical reference clock.
                if (!time_refclk.empty() && time_refclk != freq)
                    log_error("TIME-mode delays '%s' and '%s' require different REFCLK_FREQUENCY values on a shared "
                              "IDELAYCTRL clock.\n", ctx->nameOf(time_delays.front()), ctx->nameOf(ci));
                time_refclk = freq;
                time_delays.push_back(ci);
            }
            bus(ci, "CNTVALUEIN", 9);
            bus(ci, "CNTVALUEOUT", 9);
            auto cascade = str_or_default(ci->params, ctx->id("CASCADE"), "NONE");
            bool slave = cascade == "SLAVE_MIDDLE" || cascade == "SLAVE_END";
            if (!slave && cascade != "NONE" && cascade != "MASTER")
                log_error("Invalid CASCADE on '%s'.\n", ctx->nameOf(ci));
            auto unused = [&](IdString pin) {
                auto *net = ci->getPort(pin);
                if (net && net->constant_value == IdString())
                    log_error("Unexpected signal on %s.%s in CASCADE=%s mode.\n", ctx->nameOf(ci), pin.c_str(ctx),
                              cascade.c_str());
                ci->disconnectPort(pin);
            };
            if (!slave)
                unused(ctx->id("CASC_IN"));
            if (cascade == "NONE" || cascade == "SLAVE_END") {
                unused(ctx->id("CASC_RETURN"));
                if (ci->getPort(ctx->id("CASC_OUT")))
                    log_error("Unexpected CASC_OUT on '%s' in CASCADE=%s mode.\n", ctx->nameOf(ci), cascade.c_str());
            }
            if (cascade == "MASTER")
                cascade_masters.push_back(ci);
            if (slave) {
                cascade_slaves.insert(ci->name);
                // Only CASC_IN drives a slave's delay line. DATAOUT feeds
                // its predecessor's return wire, never an output pad.
                if (ci->type == id_IDELAYE3) {
                    unused(id_IDATAIN);
                    unused(ctx->id("DATAIN"));
                } else {
                    unused(id_ODATAIN);
                }
                continue;
            }
        } else {
            int width = int_or_default(ci->params, id_DATA_WIDTH, 8);
            if (width != 4 && width != 8)
                log_error("DATA_WIDTH on '%s' must be 4 or 8.\n", ctx->nameOf(ci));
            bus(ci, ci->type == id_ISERDESE3 ? "Q" : "D", 8);
        }
        if (ci->type == id_IDELAYE3) {
            auto src = str_or_default(ci->params, id_DELAY_SRC, "IDATAIN");
            if (src == "DATAIN") {
                if (str_or_default(ci->params, ctx->id("LOOPBACK"), "FALSE") == "TRUE")
                    log_error("LOOPBACK=TRUE on '%s' requires DELAY_SRC=IDATAIN.\n", ctx->nameOf(ci));
                ci->disconnectPort(id_IDATAIN);
                if (!ci->getPort(ctx->id("DATAIN")))
                    log_error("No DATAIN connected on '%s'.\n", ctx->nameOf(ci));
            } else if (src == "IDATAIN") {
                ci->disconnectPort(ctx->id("DATAIN"));
                CellInfo *io = driver(ci->getPort(id_IDATAIN));
                if (!io || io->type != id_IOB_IBUFCTRL)
                    log_error("IDATAIN on '%s' must come from an input buffer.\n", ctx->nameOf(ci));
                constrain(ci, io);
                if (auto *data = ci->getPort(id_DATAOUT))
                    for (auto &u : data->users)
                        if (u.cell->type == id_ISERDESE3 && u.port == id_D)
                            constrain(u.cell, io);
            } else {
                log_error("Invalid DELAY_SRC on '%s'.\n", ctx->nameOf(ci));
            }
        } else if (ci->type == id_ISERDESE3) {
            if (str_or_default(ci->params, ctx->id("FIFO_SYNC_MODE"), "FALSE") != "FALSE")
                log_error("FIFO_SYNC_MODE is unsupported on '%s'.\n", ctx->nameOf(ci));
            auto *delay = driver(ci->getPort(id_D));
            if (!delay || delay->type != id_IDELAYE3 || ci->getPort(id_D)->driver.port != id_DATAOUT)
                log_error("'%s' requires an HPIO input or IDELAYE3.DATAOUT.\n", ctx->nameOf(ci));
            if (!receiver_delays.insert(delay->name).second)
                log_error("'%s' cannot drive multiple receivers in one BITSLICE.\n", ctx->nameOf(delay));
            if (str_or_default(delay->params, id_DELAY_SRC, "IDATAIN") == "DATAIN") {
                // A fabric-driven IDELAY has no pad to determine its site.
                if (ci->attrs.count(id_LOC) && delay->attrs.count(id_LOC) &&
                    ci->attrs.at(id_LOC).as_string() != delay->attrs.at(id_LOC).as_string())
                    log_error("'%s' and '%s' must share a BITSLICE site.\n", ctx->nameOf(ci), ctx->nameOf(delay));
                if (ci->attrs.count(id_LOC))
                    delay->attrs[id_LOC] = ci->attrs.at(id_LOC);
                else if (delay->attrs.count(id_LOC))
                    ci->attrs[id_LOC] = delay->attrs.at(id_LOC);
                else {
                    delay->cluster = delay->name;
                    ci->cluster = delay->name;
                    delay->constr_children.push_back(ci);
                }
            }
        } else {
            CellInfo *tx = ci;
            if (ci->type == id_ODELAYE3) {
                tx = driver(ci->getPort(id_ODATAIN));
                if (!tx || tx->type != id_OSERDESE3 || ci->getPort(id_ODATAIN)->driver.port != id_OQ)
                    log_error("'%s' requires an OSERDESE3 or fabric source on ODATAIN.\n", ctx->nameOf(ci));
            }
            NetInfo *data = ci->getPort(ci == tx ? id_OQ : id_DATAOUT);
            if (!data || data->users.entries() != 1)
                log_error("'%s' requires a single dedicated output connection.\n", ctx->nameOf(ci));
            auto &sink = *data->users.begin();
            if (ci == tx && sink.cell->type == id_ODELAYE3 && sink.port == id_ODATAIN)
                continue;
            if (sink.cell->type != id_IOB_OUTBUF || sink.port != id_I)
                log_error("Expected an output buffer after '%s'.\n", ctx->nameOf(ci));
            constrain(ci, sink.cell);
            if (ci != tx)
                constrain(tx, sink.cell);
        }
    }

    pack_xcup_delay_cascades(ctx, cascade_masters, cascade_slaves);

    // UltraScale+ IDELAYCTRL maps to BITSLICE_CONTROL (one per active nibble).
    if (!time_delays.empty() && idelayctrls.empty())
        log_error("TIME-mode delay '%s' requires an IDELAYCTRL.\n", ctx->nameOf(time_delays.front()));
    if (idelayctrls.empty())
        return;

    if (idelayctrls.size() > 1) {
        packer.merge_idelayctrls(idelayctrls);
        packer.flush_cells();
    }
    CellInfo *idc = idelayctrls.front();
    auto ctrl_for_rxtx = [&](const std::string &rxtx) -> std::string {
        auto pos = rxtx.rfind('Y');
        if (!boost::starts_with(rxtx, "BITSLICE_RX_TX_X0Y") || pos == std::string::npos)
            log_error("Expected BITSLICE_RX_TX_X0Y<n> LOC, got '%s'.\n", rxtx.c_str());
        int y = std::stoi(rxtx.substr(pos + 1));
        int ctrl_y = 2 * (y / 13) + ((y % 13) >= 6 ? 1 : 0);
        return "BITSLICE_CONTROL_X0Y" + std::to_string(ctrl_y);
    };
    std::set<std::string> ctrl_sites;
    dict<std::string, int> fixed_delays;
    std::vector<CellInfo *> free_time_delays;
    for (auto *d : time_delays) {
        if (!d->attrs.count(id_LOC)) {
            free_time_delays.push_back(d);
            continue;
        }
        const auto &loc = d->attrs.at(id_LOC).as_string();
        ctrl_sites.insert(ctrl_for_rxtx(loc));
        // PDRC-184: fixed TIME delays in the same bit slice share a delay value.
        if (str_or_default(d->params, ctx->id("DELAY_TYPE"), "FIXED") == "FIXED") {
            int value = int_or_default(d->params, ctx->id("DELAY_VALUE"), 0);
            if (fixed_delays.count(loc) && fixed_delays.at(loc) != value)
                log_error("FIXED TIME-mode delays at %s must have the same DELAY_VALUE.\n", loc.c_str());
            fixed_delays[loc] = value;
        }
    }
    if (!free_time_delays.empty()) {
        if (free_time_delays.size() == 1 && ctrl_sites.empty() && !idc->attrs.count(id_LOC)) {
            CellInfo *d = free_time_delays.front();
            idc->type = id_BITSLICE_CONTROL_BEL;
            idc->renamePort(id_RDY, ctx->id("VTC_RDY"));
            d->cluster = d->name;
            idc->cluster = d->name;
            d->constr_children.push_back(idc);
            return;
        }
        log_error("Unconstrained TIME-mode delay '%s' requires a LOC to match its IDELAYCTRL nibble.\n",
                  ctx->nameOf(free_time_delays.front()));
    }
    if (idc->attrs.count(id_LOC)) {
        std::string loc = idc->attrs.at(id_LOC).as_string();
        if (!ctrl_sites.empty() && (ctrl_sites.size() != 1 || *ctrl_sites.begin() != loc))
            log_error("LOC '%s' on IDELAYCTRL '%s' does not match active TIME-mode delay nibbles.\n", loc.c_str(),
                      ctx->nameOf(idc));
        ctrl_sites.insert(loc);
    }
    if (ctrl_sites.empty()) {
        log_warning("Found IDELAYCTRL '%s' but no TIME-mode delays; leaving it unreplicated.\n", ctx->nameOf(idc));
        idc->type = id_BITSLICE_CONTROL_BEL;
        idc->renamePort(id_RDY, ctx->id("VTC_RDY"));
        return;
    }
    if (ctrl_sites.size() == 1) {
        idc->type = id_BITSLICE_CONTROL_BEL;
        idc->renamePort(id_RDY, ctx->id("VTC_RDY"));
        idc->attrs[id_LOC] = *ctrl_sites.begin();
        return;
    }
    NetInfo *rdy = idc->getPort(id_RDY);
    idc->disconnectPort(id_RDY);
    std::vector<NetInfo *> dup_rdys;
    int idx = 0;
    for (const auto &site : ctrl_sites) {
        CellInfo *dup = ctx->createCell(ctx->idf("%s$CTRL_DUP_%d", ctx->nameOf(idc), idx), id_BITSLICE_CONTROL_BEL);
        dup->addInput(id_REFCLK);
        dup->addInput(id_RST);
        dup->addOutput(ctx->id("VTC_RDY"));
        dup->connectPort(id_REFCLK, idc->getPort(id_REFCLK));
        dup->connectPort(id_RST, idc->getPort(id_RST));
        dup->attrs[id_LOC] = site;
        if (rdy) {
            NetInfo *dup_rdy = ctx->createNet(ctx->idf("%s$CTRL_DUP_%d_RDY", ctx->nameOf(idc), idx));
            dup->connectPort(ctx->id("VTC_RDY"), dup_rdy);
            dup_rdys.push_back(dup_rdy);
        }
        ++idx;
    }
    idc->disconnectPort(id_REFCLK);
    idc->disconnectPort(id_RST);
    if (rdy) {
        std::vector<NetInfo *> anded{dup_rdys.front()};
        for (size_t j = 1; j < dup_rdys.size(); ++j) {
            NetInfo *out_net = (j + 1 == dup_rdys.size())
                                       ? rdy
                                       : ctx->createNet(ctx->idf("%s$ANDED_RDY_%zu", ctx->nameOf(idc), j));
            packer.create_lut(idc->name.str(ctx) + "/RDY_AND_LUT_" + std::to_string(j), {anded.at(j - 1), dup_rdys.at(j)},
                              out_net, Property(8));
            anded.push_back(out_net);
        }
    }
    packer.packed_cells.insert(idc->name);
    packer.flush_cells();
}

void XC7Packer::pack_iologic()
{
    log_info("Packing IOLOGIC...\n");
    if (boost::starts_with(ctx->args.device, "xcku")) {
        pack_xcup_ddr(*this);
        pack_xcup_iologic(*this);
        return;
    }
    dict<IdString, BelId> iodelay_to_io;
    dict<IdString, XFormRule> iologic_rules;

    // IDDR
    iologic_rules[id_IDDR].new_type = id_ILOGICE3_IFF;
    iologic_rules[id_IDDR].port_multixform[id_C] = {id_CK, id_CKB};
    iologic_rules[id_IDDR].port_xform[id_S] = id_SR;
    iologic_rules[id_IDDR].port_xform[id_R] = id_SR;
    // The library calls the clock inversion IS_C_INVERTED, the FASM writer
    // IS_CLK_INVERTED, as for the SERDES cells.
    iologic_rules[id_IDDR].param_xform[id_IS_C_INVERTED] = id_IS_CLK_INVERTED;

    // SERDES
    iologic_rules[id_ISERDESE2].new_type = id_ISERDESE2_ISERDESE2;
    iologic_rules[id_OSERDESE2].new_type = id_OSERDESE2_OSERDESE2;

    // DELAY
    iologic_rules[id_IDELAYE2].new_type = id_IDELAYE2_IDELAYE2;
    iologic_rules[id_ODELAYE2].new_type = id_ODELAYE2_ODELAYE2;

    // Handles pseudo-diff output buffers without finding multiple sinks
    auto find_p_outbuf = [&](NetInfo *net) {
        CellInfo *outbuf = nullptr;
        for (auto &usr : net->users) {
            IdString type = usr.cell->type;
            if (type.in(id_IOB33_OUTBUF, id_IOB33M_OUTBUF, id_IOB18_OUTBUF_DCIEN, id_IOB18M_OUTBUF_DCIEN)) {
                if (outbuf != nullptr)
                    return (CellInfo *)nullptr; // drives multiple outputs
                outbuf = usr.cell;
            } else if (type == id_ODELAYE2) {
                auto dataout = usr.cell->ports.find(id_DATAOUT);
                if (dataout != usr.cell->ports.end()) {
                    for (auto &user : dataout->second.net->users) {
                        IdString dataout_type = user.cell->type;
                        if (dataout_type.in(id_IOB18_OUTBUF_DCIEN, id_IOB18M_OUTBUF_DCIEN)) {
                            if (outbuf != nullptr)
                                return (CellInfo *)nullptr; // drives multiple outputs
                            outbuf = user.cell;
                        }
                    }
                } else {
                    if (outbuf != nullptr)
                        return (CellInfo *)nullptr; // drives multiple outputs
                }
            }
        }
        return outbuf;
    };

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_IDELAYE2) {
            NetInfo *d = ci->getPort(id_IDATAIN);
            if (!d || !d->driver.cell)
                log_error("%s '%s' has disconnected IDATAIN input\n", ci->type.c_str(ctx), ctx->nameOf(ci));
            CellInfo *drv = d->driver.cell;
            BelId io_bel;
            if (boost::contains(drv->type.str(ctx), "INBUF_EN") || boost::contains(drv->type.str(ctx), "INBUF_DCIEN"))
                io_bel = drv->bel;
            else
                log_error("%s '%s' has IDATAIN input connected to illegal cell type %s\n", ci->type.c_str(ctx),
                          ctx->nameOf(ci), drv->type.c_str(ctx));
            SiteIndex iol_site = get_idelay_site(io_bel, ci);

            BelId idelay_bel = uarch->get_site_bel(iol_site, id_IDELAYE2);
            NPNR_ASSERT(idelay_bel != BelId());
            log_info("   binding input delay cell '%s' to bel '%s'\n", ctx->nameOf(ci), ctx->nameOfBel(idelay_bel));
            ctx->bindBel(idelay_bel, ci, STRENGTH_LOCKED);

            ci->attrs[id_X_IO_BEL] = ctx->getBelName(io_bel).str(ctx);
            iodelay_to_io[ci->name] = io_bel;
        } else if (ci->type == id_ODELAYE2) {
            NetInfo *dataout = ci->getPort(id_DATAOUT);
            if (!dataout || dataout->users.empty())
                log_error("%s '%s' has disconnected DATAOUT input\n", ci->type.c_str(ctx), ctx->nameOf(ci));
            BelId io_bel;
            auto no_users = dataout->users.entries();
            for (auto userport : dataout->users) {
                CellInfo *user = userport.cell;
                auto user_type = user->type.str(ctx);
                // OBUFDS has the negative pin connected to an inverter
                if (no_users == 2 && user_type == "INVERTER")
                    continue;
                // yosys emits a plain IOB33_OUTBUF (no tristate/DCI suffix) when
                // an output's tristate is constant-enabled, and ODELAYE2's
                // DATAOUT legitimately drives that shape as well as the
                // OUTBUF_EN/OUTBUF_DCIEN ones.
                if (boost::contains(user_type, "OUTBUF"))
                    io_bel = user->bel;
                else
                    // TODO: support SIGNAL_PATTERN = CLOCK
                    log_error("%s '%s' has DATAOUT connected to unsupported cell type %s\n", ci->type.c_str(ctx),
                              ctx->nameOf(ci), user_type.c_str());
            }
            SiteIndex iol_site = get_odelay_site(io_bel, ci);

            BelId odelay_bel = uarch->get_site_bel(iol_site, id_ODELAYE2);
            NPNR_ASSERT(odelay_bel != BelId());
            log_info("   binding output delay cell '%s' to bel '%s'\n", ctx->nameOf(ci), ctx->nameOfBel(odelay_bel));
            ctx->bindBel(odelay_bel, ci, STRENGTH_LOCKED);

            ci->attrs[id_X_IO_BEL] = ctx->getBelName(io_bel).str(ctx);
            iodelay_to_io[ci->name] = io_bel;
        }
    }

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_ODDR) {
            NetInfo *q = ci->getPort(id_Q);
            if (q == nullptr || q->users.empty())
                log_error("%s '%s' has disconnected Q output\n", ci->type.c_str(ctx), ctx->nameOf(ci));
            BelId io_bel;
            CellInfo *ob = find_p_outbuf(q);
            if (ob != nullptr)
                io_bel = ob->bel;
            else
                log_error("%s '%s' has illegal fanout on Q output\n", ci->type.c_str(ctx), ctx->nameOf(ci));
            SiteIndex ol_site = get_ologic_site(io_bel, ci);

            PortRef dest_port = *q->users.begin();
            auto is_tristate = dest_port.port == id_TRI;

            dict<IdString, XFormRule> oddr_rules;
            if (boost::contains(uarch->get_site_name(ol_site).str(ctx), "IOB18"))
                oddr_rules[id_ODDR].new_type = is_tristate ? id_OLOGICE2_TFF : id_OLOGICE2_OUTFF;
            else
                oddr_rules[id_ODDR].new_type = is_tristate ? id_OLOGICE3_TFF : id_OLOGICE3_OUTFF;
            oddr_rules[id_ODDR].port_xform[id_C] = id_CK;
            oddr_rules[id_ODDR].port_xform[id_S] = id_SR;
            oddr_rules[id_ODDR].port_xform[id_R] = id_SR;
            oddr_rules[id_ODDR].param_xform[id_IS_C_INVERTED] = id_IS_CLK_INVERTED;
            // An inverted clock goes into the site's clock inverter, as in
            // Vivado; as a fabric LUT it would take the clock off the clock
            // network.
            fold_inverter(ci, "C");
            xform_cell(oddr_rules, ci);

            BelId oddr_bel = uarch->get_site_bel(ol_site, is_tristate ? ctx->id("TFF") : ctx->id("OUTFF"));
            NPNR_ASSERT(oddr_bel != BelId());
            log_info("   binding output DDR cell '%s' to bel '%s'\n", ctx->nameOf(ci), ctx->nameOfBel(oddr_bel));
            ctx->bindBel(oddr_bel, ci, STRENGTH_LOCKED);
        } else if (ci->type == id_OSERDESE2) {
            fold_inverter(ci, "CLK");

            NetInfo *shiftin1 = ci->getPort(id_SHIFTIN1), *shiftin2 = ci->getPort(id_SHIFTIN2),
                    *tbytein = ci->getPort(id_TBYTEIN);

            // If connected to ground (i.e. unused) this can't actually be routed so remove it
            if (shiftin1 && shiftin1->name == ctx->id("$PACKER_GND_NET")) {
                ci->disconnectPort(id_SHIFTIN1);
                shiftin1 = nullptr;
            }
            if (shiftin2 && shiftin2->name == ctx->id("$PACKER_GND_NET")) {
                ci->disconnectPort(id_SHIFTIN2);
                shiftin2 = nullptr;
            }
            if (tbytein && tbytein->name == ctx->id("$PACKER_GND_NET")) {
                ci->disconnectPort(id_TBYTEIN);
                tbytein = nullptr;
            }

            auto serdes_mode = str_or_default(ci->params, id_SERDES_MODE, "MASTER");

            if (serdes_mode == "MASTER") {
                NetInfo *q = ci->getPort(id_OQ);
                NetInfo *ofb = ci->getPort(id_OFB);
                bool q_disconnected = !q || q->users.empty();
                bool ofb_disconnected = !ofb || ofb->users.empty();
                if (q_disconnected && ofb_disconnected) {
                    log_error("%s '%s' has disconnected OQ/OFB output ports\n", ci->type.c_str(ctx), ctx->nameOf(ci));
                }
                BelId io_bel;
                CellInfo *ob = !q_disconnected ? find_p_outbuf(q) : find_p_outbuf(ofb);
                bool ofb_loops_back_to_iserdes =
                        ofb && ofb->users.entries() == 1 && (*ofb->users.begin()).cell->type == id_ISERDESE2;
                if (ob != nullptr) {
                    io_bel = ob->bel;
                } else if (ofb_loops_back_to_iserdes) {
                    // OFB loopback (e.g. DDR read calibration): OSERDESE2's OFB
                    // feeds an ISERDESE2, so there is no IOB to anchor on; the
                    // pair is bound to a free OSERDES/ISERDES site pair after
                    // the main loop.  (Port of nextpnr-xilinx OFB support.)
                    unconstrained_oserdes.insert(ci);
                    continue;
                } else {
                    log_error("%s '%s' has illegal fanout on OQ or OFB output\n", ci->type.c_str(ctx), ctx->nameOf(ci));
                }

                SiteIndex ol_site = get_ologic_site(io_bel, ci);

                BelId oserdes_bel = uarch->get_site_bel(ol_site, id_OSERDESE2);
                NPNR_ASSERT(oserdes_bel != BelId());
                log_info("   binding output SERDES cell '%s' to bel '%s'\n", ctx->nameOf(ci),
                         ctx->nameOfBel(oserdes_bel));
                ctx->bindBel(oserdes_bel, ci, STRENGTH_LOCKED);

                if (shiftin1 != nullptr || shiftin2 != nullptr) {
                    CellInfo *cascaded_cell = shiftin1 ? shiftin1->driver.cell : shiftin2->driver.cell;
                    if (!cascaded_cell || !cascaded_cell->type.in(id_OSERDESE2))
                        log_error("OSERDESE2 cell '%s' has SHIFTIN driven by illegal cell '%s'\n", ctx->nameOf(ci),
                                  cascaded_cell ? ctx->nameOf(cascaded_cell) : "");

                    // cascaded location is one below master, so place the cascaded cell there
                    SiteIndex cascade_site = uarch->rel_site(ol_site, 0, -1);
                    NPNR_ASSERT(cascade_site != SiteIndex());
                    BelId cascade_bel = uarch->get_site_bel(cascade_site, id_OSERDESE2);
                    NPNR_ASSERT(cascade_bel != BelId());
                    log_info("   binding cascaded output SERDES cell '%s' to bel '%s'\n", ctx->nameOf(cascaded_cell),
                             ctx->nameOfBel(cascade_bel));
                    ctx->bindBel(cascade_bel, cascaded_cell, STRENGTH_LOCKED);
                }

            } else if (serdes_mode == "SLAVE") {

                NetInfo *shiftout1 = ci->getPort(id_SHIFTOUT1);
                NetInfo *shiftout2 = ci->getPort(id_SHIFTOUT2);
                if (!shiftout1 && !shiftout2)
                    log_error("OSERDESE2 cell '%s' with SERDES_MODE SLAVE must have SHIFTOUT1/2 connected.\n",
                              ctx->nameOf(ci));
                for (auto net : {shiftout1, shiftout2}) {
                    if (!net)
                        continue;
                    if (net->users.entries() != 1)
                        log_error(
                                "OSERDESE2 cell '%s' with SERDES_MODE SLAVE has multiple fanout on SHIFTOUT net '%s'\n",
                                ctx->nameOf(ci), ctx->nameOf(net));
                    auto usr = *(net->users.begin());
                    if (usr.cell->type != id_OSERDESE2 || !usr.port.in(id_SHIFTIN1, id_SHIFTIN2))
                        log_error("OSERDESE2 cell '%s' has SHIFTOUT driving illegal cell port '%s.%s'\n",
                                  ctx->nameOf(ci), ctx->nameOf(usr.cell), ctx->nameOf(usr.port));
                }
            } else {
                log_error("OSERDESE2 cell '%s' has unsupported SERDES_MODE '%s'\n", ctx->nameOf(ci),
                          serdes_mode.c_str());
            }

        } else if (ci->type == id_IDDR) {
            fold_inverter(ci, "C");

            BelId io_bel;
            NetInfo *d = ci->getPort(id_D);
            if (!d || !d->driver.cell)
                log_error("%s '%s' has disconnected D input\n", ci->type.c_str(ctx), ctx->nameOf(ci));
            CellInfo *drv = d->driver.cell;
            if (boost::contains(drv->type.str(ctx), "INBUF_EN") || boost::contains(drv->type.str(ctx), "INBUF_DCIEN"))
                io_bel = drv->bel;
            else if (boost::contains(drv->type.str(ctx), "IDELAYE2") && d->driver.port == id_DATAOUT)
                io_bel = iodelay_to_io.at(drv->name);
            else
                log_error("%s '%s' has D input connected to illegal cell type %s\n", ci->type.c_str(ctx),
                          ctx->nameOf(ci), drv->type.c_str(ctx));

            SiteIndex il_site = get_ilogic_site(io_bel, ci);

            BelId iddr_bel = uarch->get_site_bel(il_site, ctx->id("IFF"));
            NPNR_ASSERT(iddr_bel != BelId());
            log_info("   binding input DDR cell '%s' to bel '%s'\n", ctx->nameOf(ci), ctx->nameOfBel(iddr_bel));
            ctx->bindBel(iddr_bel, ci, STRENGTH_LOCKED);
        } else if (ci->type == id_ISERDESE2) {
            fold_inverter(ci, "CLK");
            fold_inverter(ci, "CLKB");
            fold_inverter(ci, "OCLKB");

            // A constant on SHIFTIN1/2, OCLK or OCLKB cannot be routed: the
            // SHIFTINs are reachable only from the master's SHIFTOUTs, and the
            // site's OCLK and OCLKB inverters only from a clock.  A master
            // ignores its SHIFTINs, and in NETWORKING mode OCLK is unused, so
            // treat such a pin as unconnected.  The tie-off pass has turned
            // a 0 on OCLK/OCLKB into VCC plus an IS_..._INVERTED, so that
            // parameter goes too.  The MEMORY and OVERSAMPLE modes capture
            // on OCLK, so there a constant one is an error.
            auto is_constant = [&](NetInfo *net) {
                return net != nullptr && (net->name == ctx->id("$PACKER_GND_NET") ||
                                          net->name == ctx->id("$PACKER_VCC_NET"));
            };
            const bool is_slave = str_or_default(ci->params, id_SERDES_MODE, "MASTER") == "SLAVE";
            for (IdString port : {id_SHIFTIN1, id_SHIFTIN2}) {
                const bool shiftin_is_not_constant = !is_constant(ci->getPort(port));
                if (shiftin_is_not_constant)
                    continue;
                const bool shiftin_requires_master = is_slave;
                if (shiftin_requires_master)
                    log_error("%s '%s' is a SLAVE with %s tied to a constant; it must come from the master's "
                              "SHIFTOUT%c\n",
                              ci->type.c_str(ctx), ctx->nameOf(ci), port.c_str(ctx), port.str(ctx).back());
                ci->disconnectPort(port);
            }
            const std::string interface_type = str_or_default(ci->params, id_INTERFACE_TYPE, "NETWORKING");
            for (IdString port : {id_OCLK, id_OCLKB}) {
                const bool oclk_is_not_constant = !is_constant(ci->getPort(port));
                if (oclk_is_not_constant)
                    continue;
                const bool interface_uses_oclk = interface_type != "NETWORKING";
                if (interface_uses_oclk)
                    log_error("%s '%s' has %s tied to a constant, but INTERFACE_TYPE %s needs a clock on it\n",
                              ci->type.c_str(ctx), ctx->nameOf(ci), port.c_str(ctx), interface_type.c_str());
                ci->disconnectPort(port);
                // Found by name rather than with ctx->idf, which would intern a
                // new IdString and shift every id created after it.
                const std::string inverted = "IS_" + port.str(ctx) + "_INVERTED";
                for (auto it = ci->params.begin(); it != ci->params.end(); ++it) {
                    const bool is_inverted_parameter = it->first.str(ctx) == inverted;
                    if (is_inverted_parameter) {
                        ci->params.erase(it);
                        break;
                    }
                }
            }

            // OFB loopback: the data path is the partner OSERDESE2's OFB
            // output, so the cell has no IOB / IDELAYE2 to anchor on and is
            // bound next to its OSERDESE2 in the unconstrained pass below.
            // Two shapes exist: the OSERDESE2's OFB drives the ISERDESE2's D,
            // or it drives the ISERDESE2's OFB input while D and DDLY are
            // deliberately left open -- the DDR3 read-calibration training
            // ISERDES, exactly as Xilinx's DDR3 PHY example (and Vivado)
            // instantiates it.
            {
                NetInfo *d_ofb = ci->getPort(id_D);
                const bool d_driven_by_oserdes_ofb = d_ofb && d_ofb->driver.cell &&
                                                     d_ofb->driver.cell->type == id_OSERDESE2 &&
                                                     d_ofb->driver.port == id_OFB;
                NetInfo *ofb_in = ci->getPort(id_OFB);
                const bool ofb_input_driven_by_oserdes_ofb =
                        ofb_in && ofb_in->driver.cell && ofb_in->driver.cell->type == id_OSERDESE2 &&
                        ofb_in->driver.port == id_OFB;
                const bool data_comes_from_oserdes_ofb = d_driven_by_oserdes_ofb || ofb_input_driven_by_oserdes_ofb;
                if (data_comes_from_oserdes_ofb)
                    continue;
            }

            std::string iobdelay = str_or_default(ci->params, id_IOBDELAY, "NONE");
            BelId io_bel;

            if (iobdelay == "IFD") {
                NetInfo *d = ci->getPort(id_DDLY);
                if (!d || !d->driver.cell)
                    log_error("%s '%s' has disconnected DDLY input\n", ci->type.c_str(ctx), ctx->nameOf(ci));
                CellInfo *drv = d->driver.cell;
                if (boost::contains(drv->type.str(ctx), "IDELAYE2") && d->driver.port == id_DATAOUT)
                    io_bel = iodelay_to_io.at(drv->name);
                else
                    log_error("%s '%s' has DDLY input connected to illegal cell type %s\n", ci->type.c_str(ctx),
                              ctx->nameOf(ci), drv->type.c_str(ctx));
            } else if (iobdelay == "NONE") {
                NetInfo *d = ci->getPort(id_D);
                if (!d || !d->driver.cell)
                    log_error("%s '%s' has disconnected D input\n", ci->type.c_str(ctx), ctx->nameOf(ci));
                CellInfo *drv = d->driver.cell;
                if (boost::contains(drv->type.str(ctx), "INBUF_EN") ||
                    boost::contains(drv->type.str(ctx), "INBUF_DCIEN"))
                    io_bel = drv->bel;
                else
                    log_error("%s '%s' has D input connected to illegal cell type %s\n", ci->type.c_str(ctx),
                              ctx->nameOf(ci), drv->type.c_str(ctx));
            } else {
                log_error("%s '%s' has unsupported IOBDELAY value '%s'\n", ci->type.c_str(ctx), ctx->nameOf(ci),
                          iobdelay.c_str());
            }

            SiteIndex il_site = get_ilogic_site(io_bel, ci);

            BelId iserdes_bel = uarch->get_site_bel(il_site, id_ISERDESE2);
            NPNR_ASSERT(iserdes_bel != BelId());
            log_info("   binding input SERDES cell '%s' to bel '%s'\n", ctx->nameOf(ci), ctx->nameOfBel(iserdes_bel));
            ctx->bindBel(iserdes_bel, ci, STRENGTH_LOCKED);
        }
    }

    // OFB-loopback pairs: an OSERDESE2 whose OFB feeds an ISERDESE2 has no
    // IOB to anchor on, so bind the pair to a free OSERDES/ISERDES site pair
    // -- one whose tile can actually carry the feedback, and the bel the
    // design pinned if it pinned one.
    // The two cells only work as a pair -- the feedback runs inside one tile --
    // so a pin on either decides where both go, and a pin that would separate
    // them is reported instead of honoured.
    // (Port of nextpnr-xilinx unconstrained-OSERDESE2 support.)
    //
    // A pinned bel is resolved by name and checked to be of the type the cell
    // needs: a name that resolves to another site type would otherwise be bound
    // to a cell that cannot sit there.
    auto pinned_bel = [&](CellInfo *cell, IdString expected_type) {
        const std::string name = cell->attrs.at(id_BEL).as_string();
        BelId bel = BelId();
        try {
            bel = ctx->getBelByNameStr(name);
        } catch (const std::out_of_range &) {
            // a name whose tile is not on this device throws instead of
            // returning an empty bel
        }
        const bool bel_exists = (bel != BelId());
        if (!bel_exists)
            log_error("%s '%s' is pinned to a bel this device does not have ('%s')\n", cell->type.c_str(ctx),
                      ctx->nameOf(cell), name.c_str());
        const bool bel_is_the_type_the_cell_needs = ctx->getBelType(bel) == expected_type;
        if (!bel_is_the_type_the_cell_needs)
            log_error("%s '%s' is pinned to bel '%s', which is a %s, not a %s\n", cell->type.c_str(ctx),
                      ctx->nameOf(cell), name.c_str(), ctx->getBelType(bel).c_str(ctx), expected_type.c_str(ctx));
        return bel;
    };

    for (auto ci : unconstrained_oserdes) {
        NetInfo *ofb = ci->getPort(id_OFB);
        NPNR_ASSERT(ofb != nullptr && ofb->users.entries() == 1);
        CellInfo *iserdes = (*ofb->users.begin()).cell;
        NPNR_ASSERT(iserdes->type == id_ISERDESE2);

        const bool oserdes_was_pinned = ci->attrs.count(id_BEL) != 0;
        const bool iserdes_was_pinned = iserdes->attrs.count(id_BEL) != 0;

        BelId oserdes_bel = BelId();
        if (oserdes_was_pinned) {
            oserdes_bel = pinned_bel(ci, id_OSERDESE2_OSERDESE2);
        } else if (iserdes_was_pinned) {
            // The OSERDESE2 has to land in the OLOGIC half of whatever tile the
            // ISERDESE2 was pinned into.
            BelId pinned_iserdes_bel = pinned_bel(iserdes, id_ISERDESE2_ISERDESE2);
            SiteIndex ol_site = get_ologic_site_for_ilogic(uarch->get_bel_site(pinned_iserdes_bel));
            oserdes_bel = uarch->get_site_bel(ol_site, id_OSERDESE2);
        } else {
            for (auto bel : ctx->getBels()) {
                bool is_free_oserdes_bel = ctx->getBelType(bel) == id_OSERDESE2_OSERDESE2 && ctx->checkBelAvail(bel);
                if (!is_free_oserdes_bel)
                    continue;
                // A _SING I/O tile carries a single IOLOGIC/OLOGIC pair and the
                // database has no feedback pips for it, so a pair placed there
                // captures nothing: the DDR3 PHY's read-training ISERDES then
                // sits in BITSLIP_DQS_TRAIN_1 for ever and the controller never
                // reaches DONE_CALIBRATE.  Measured on an Arty S7 (xc7s50): the
                // pair the placer put in LIOI3_SING_X0Y149 never saw the
                // training pattern, the one in LIOI3_X0Y147 did.
                const bool tile_has_no_feedback_pips = boost::contains(uarch->tile_name(bel.tile), "_SING");
                if (tile_has_no_feedback_pips)
                    continue;
                oserdes_bel = bel;
                break;
            }
        }
        if (oserdes_bel == BelId())
            log_error("IO placer ran out of available OSERDESE2 bels (%d unconstrained)\n",
                      int(unconstrained_oserdes.size()));
        const bool oserdes_bel_is_taken = !ctx->checkBelAvail(oserdes_bel);
        if (oserdes_bel_is_taken)
            log_error("OSERDESE2 '%s' cannot take bel '%s': '%s' holds it\n", ctx->nameOf(ci), ctx->nameOfBel(oserdes_bel),
                      ctx->nameOf(ctx->getBoundBelCell(oserdes_bel)));
        ctx->bindBel(oserdes_bel, ci, STRENGTH_LOCKED);

        BelId iserdes_bel = BelId();
        if (iserdes_was_pinned) {
            iserdes_bel = pinned_bel(iserdes, id_ISERDESE2_ISERDESE2);
        } else {
            SiteIndex il_site = get_ilogic_site_for_ologic(uarch->get_bel_site(oserdes_bel));
            iserdes_bel = uarch->get_site_bel(il_site, id_ISERDESE2);
        }
        NPNR_ASSERT(iserdes_bel != BelId());
        // The feedback the pair exists for runs between the two sites of one
        // tile, so a pin that puts them in different tiles cannot work.
        const bool pair_is_split_across_tiles = iserdes_bel.tile != oserdes_bel.tile;
        if (pair_is_split_across_tiles)
            log_error("OFB loopback pair '%s'/'%s' is pinned into two tiles ('%s' and '%s')\n", ctx->nameOf(ci),
                      ctx->nameOf(iserdes), ctx->nameOfBel(oserdes_bel), ctx->nameOfBel(iserdes_bel));
        const bool iserdes_bel_is_taken = !ctx->checkBelAvail(iserdes_bel);
        if (iserdes_bel_is_taken)
            log_error("ISERDESE2 '%s' cannot take bel '%s': '%s' holds it\n", ctx->nameOf(iserdes),
                      ctx->nameOfBel(iserdes_bel), ctx->nameOf(ctx->getBoundBelCell(iserdes_bel)));
        ctx->bindBel(iserdes_bel, iserdes, STRENGTH_LOCKED);
        log_info("   binding OFB loopback pair '%s'/'%s' to bels '%s' and '%s'\n", ctx->nameOf(ci),
                 ctx->nameOf(iserdes), ctx->nameOfBel(oserdes_bel), ctx->nameOfBel(iserdes_bel));
    }

    flush_cells();
    generic_xform(iologic_rules, false);
    flush_cells();
}

SiteIndex XC7Packer::get_ilogic_site_for_ologic(SiteIndex ologic_site)
{
    const auto &sites = uarch->tile_extra_data(ologic_site.tile)->sites;
    const auto &odata = sites[ologic_site.site];
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        const auto &s = sites[i];
        bool is_sibling_ilogic = boost::starts_with(IdString(s.name_prefix).str(ctx), "ILOGIC") &&
                                 s.site_x == odata.site_x && s.site_y == odata.site_y;
        if (is_sibling_ilogic)
            return SiteIndex(ologic_site.tile, i);
    }
    NPNR_ASSERT_FALSE("failed to find sibling ILOGIC site for OSERDESE2");
}

SiteIndex XC7Packer::get_ologic_site_for_ilogic(SiteIndex ilogic_site)
{
    const auto &sites = uarch->tile_extra_data(ilogic_site.tile)->sites;
    const auto &idata = sites[ilogic_site.site];
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        const auto &s = sites[i];
        bool is_sibling_ologic = boost::starts_with(IdString(s.name_prefix).str(ctx), "OLOGIC") &&
                                 s.site_x == idata.site_x && s.site_y == idata.site_y;
        if (is_sibling_ologic)
            return SiteIndex(ilogic_site.tile, i);
    }
    NPNR_ASSERT_FALSE("failed to find sibling OLOGIC site for ISERDESE2");
}

// Several IDELAYCTRLs, as when two interfaces each bring their own, become
// one: the per-region copies made below serve every I/ODELAY anyway.  They
// must share a REFCLK (telling them apart would need IODELAY_GROUP, which is
// not supported); differing resets are ORed, so any of them resets the
// copies, and every RDY is the AND of all the copies.  The first cell stands
// for the others, whose names are kept in X_MERGED_IDELAYCTRLS for the
// placement dump.
void XC7Packer::merge_idelayctrls(const std::vector<CellInfo *> &idelayctrls)
{
    CellInfo *keep = idelayctrls.front();
    NetInfo *refclk = keep->getPort(id_REFCLK);
    for (CellInfo *other : idelayctrls) {
        const bool refclk_differs = other->getPort(id_REFCLK) != refclk;
        if (refclk_differs)
            log_error("IDELAYCTRL cells '%s' and '%s' have different REFCLK nets; several IDELAYCTRLs are only "
                      "supported on a shared REFCLK (IODELAY_GROUP is not supported)\n",
                      ctx->nameOf(keep), ctx->nameOf(other));
    }

    // A reset tied low resets nothing, so it does not take part in the OR.
    std::vector<NetInfo *> resets;
    for (CellInfo *ci : idelayctrls) {
        NetInfo *rst = ci->getPort(id_RST);
        const bool resets_something = rst != nullptr && rst->name != ctx->id("$PACKER_GND_NET");
        const bool reset_is_new = resets_something && std::find(resets.begin(), resets.end(), rst) == resets.end();
        if (reset_is_new)
            resets.push_back(rst);
    }
    NetInfo *merged_rst = resets.empty() ? nullptr : resets.front();
    for (size_t j = 1; j < resets.size(); j++) {
        NetInfo *ored = create_internal_net(keep->name, "MERGED_RST_" + std::to_string(j), false);
        create_lut(keep->name.str(ctx) + "/RST_OR_LUT_" + std::to_string(j), {merged_rst, resets.at(j)}, ored,
                   Property(14));
        merged_rst = ored;
    }
    const bool keep_needs_merged_rst = merged_rst != nullptr && keep->getPort(id_RST) != merged_rst;
    if (keep_needs_merged_rst) {
        keep->disconnectPort(id_RST);
        keep->connectPort(id_RST, merged_rst);
    }

    NetInfo *rdy = keep->getPort(id_RDY);
    std::vector<std::string> merged_names;
    for (CellInfo *other : idelayctrls) {
        const bool is_the_kept_one = other == keep;
        if (is_the_kept_one)
            continue;
        merged_names.push_back(other->name.str(ctx));
        NetInfo *other_rdy = other->getPort(id_RDY);
        other->disconnectPort(id_RDY);
        const bool nothing_to_move = other_rdy == nullptr || other_rdy == rdy;
        if (nothing_to_move) {
            // nothing to move
        } else {
            const bool keep_has_no_rdy = rdy == nullptr;
            if (keep_has_no_rdy) {
                keep->connectPort(id_RDY, other_rdy);
                rdy = other_rdy;
            } else {
                std::vector<PortRef> users;
                for (const PortRef &usr : other_rdy->users)
                    users.push_back(usr);
                for (const PortRef &usr : users) {
                    usr.cell->disconnectPort(usr.port);
                    usr.cell->connectPort(usr.port, rdy);
                }
            }
        }
        other->disconnectPort(id_REFCLK);
        other->disconnectPort(id_RST);
        packed_cells.insert(other->name);
    }
    keep->attrs[ctx->id("X_MERGED_IDELAYCTRLS")] = boost::algorithm::join(merged_names, " ");
    log_info("Merged %d IDELAYCTRL cells into '%s'\n", int(idelayctrls.size()), ctx->nameOf(keep));
}

void XC7Packer::pack_idelayctrl()
{
    std::vector<CellInfo *> idelayctrls;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        const bool is_idelayctrl = ci->type == id_IDELAYCTRL;
        if (is_idelayctrl)
            idelayctrls.push_back(ci);
    }
    const bool no_idelayctrl = idelayctrls.empty();
    if (no_idelayctrl)
        return;
    const bool several_idelayctrls = idelayctrls.size() > 1;
    if (several_idelayctrls) {
        merge_idelayctrls(idelayctrls);
        flush_cells();
    }
    CellInfo *idelayctrl = idelayctrls.front();
    std::set<SiteIndex> ioctrl_sites;
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type.in(id_IDELAYE2_IDELAYE2, id_ODELAYE2_ODELAYE2)) {
            if (ci->bel == BelId())
                continue;
            ioctrl_sites.insert(get_ioctrl_site(ctx->getBelByNameStr(ci->attrs.at(id_X_IO_BEL).as_string())));
        }
    }
    const bool design_has_no_iodelays = ioctrl_sites.empty();
    if (design_has_no_iodelays) {
        // An IDELAYCTRL in a design with no I/ODELAYs is useless but legal --
        // Vivado places it and drives RDY rather than rejecting the design, and a
        // design can legitimately arrive in that state after optimisation removed
        // the last delay element. Warn, rename the cell so it still gets placed,
        // and stop here. (port of nextpnr-xilinx 06769c05)
        //
        // The early return is load-bearing, not tidiness: falling through would
        // leave dup_rdys empty, and the RDY-AND tree below calls dup_rdys.front().
        log_warning("Found IDELAYCTRL '%s' but no I/ODELAYs; leaving it unreplicated\n",
                    ctx->nameOf(idelayctrl));
        ioctrl_rules[id_IDELAYCTRL].new_type = id_IDELAYCTRL_IDELAYCTRL;
        generic_xform(ioctrl_rules);
        return;
    }
    NetInfo *rdy = idelayctrl->getPort(id_RDY);
    idelayctrl->disconnectPort(id_RDY);
    std::vector<NetInfo *> dup_rdys;
    int i = 0;
    for (auto site : ioctrl_sites) {
        CellInfo *dup_idc =
                create_cell(id_IDELAYCTRL, int_name(idelayctrl->name, "CTRL_DUP_" + std::to_string(i), false));
        dup_idc->connectPort(id_REFCLK, idelayctrl->getPort(id_REFCLK));
        dup_idc->connectPort(id_RST, idelayctrl->getPort(id_RST));
        const bool has_merged_names = idelayctrl->attrs.count(ctx->id("X_MERGED_IDELAYCTRLS"));
        if (has_merged_names)
            dup_idc->attrs[ctx->id("X_MERGED_IDELAYCTRLS")] = idelayctrl->attrs.at(ctx->id("X_MERGED_IDELAYCTRLS"));
        if (rdy) {
            NetInfo *dup_rdy =
                    (ioctrl_sites.size() == 1)
                            ? rdy
                            : create_internal_net(idelayctrl->name, "CTRL_DUP_" + std::to_string(i) + "_RDY", false);
            dup_idc->connectPort(id_RDY, dup_rdy);
            dup_rdys.push_back(dup_rdy);
        }
        BelId idc_bel = uarch->get_site_bel(site, id_IDELAYCTRL);
        NPNR_ASSERT(idc_bel != BelId());
        ctx->bindBel(idc_bel, dup_idc, STRENGTH_LOCKED);
        ++i;
    }
    idelayctrl->disconnectPort(id_REFCLK);
    idelayctrl->disconnectPort(id_RST);

    if (rdy != nullptr) {
        // AND together all the RDY signals
        std::vector<NetInfo *> int_anded_rdy;
        int_anded_rdy.push_back(dup_rdys.front());
        for (size_t j = 1; j < dup_rdys.size(); j++) {
            NetInfo *anded_net =
                    (j == (dup_rdys.size() - 1))
                            ? rdy
                            : create_internal_net(idelayctrl->name, "ANDED_RDY_" + std::to_string(j), false);
            create_lut(idelayctrl->name.str(ctx) + "/RDY_AND_LUT_" + std::to_string(j),
                       {int_anded_rdy.at(j - 1), dup_rdys.at(j)}, anded_net, Property(8));
            int_anded_rdy.push_back(anded_net);
        }
    }

    packed_cells.insert(idelayctrl->name);
    flush_cells();

    ioctrl_rules[id_IDELAYCTRL].new_type = id_IDELAYCTRL_IDELAYCTRL;

    generic_xform(ioctrl_rules);
}

// The BSCAN bel of every site that serves a user JTAG chain, keyed by the
// chain number.
//
// USER<n> is served by site BSCAN_X0Y<n-1>.  The site is not just an address
// the cell could have taken: its pins *are* that chain's SEL, CAPTURE, SHIFT
// and DRCK wires, so a BSCAN bound elsewhere sees the other chain, however
// its JTAG_CHAIN parameter reads -- that parameter only drives the
// JTAG_CHAIN_<n> bit, a device-wide configuration, not the routing.
//
// A site's name is what says which chain it serves, and the name comes from
// the architecture rather than from text matched against a bel name: this is
// a lookup of the site serving a chain, so a device database whose names do
// not match must give an error, not leave the instance to be placed anywhere.
dict<int, BelId> XC7Packer::bscan_bels_by_chain()
{
    const std::string bscan_site_prefix = "BSCAN_X0Y";
    dict<int, BelId> by_chain;
    for (BelId bel : ctx->getBels()) {
        bool is_bscan_bel = ctx->getBelType(bel) == id_BSCAN;
        if (!is_bscan_bel)
            continue;
        std::string site_name = uarch->get_site_name(uarch->get_bel_site(bel)).str(ctx);
        bool is_bscan_site = boost::starts_with(site_name, bscan_site_prefix);
        if (!is_bscan_site)
            continue;
        // BSCAN_X0Y<chain-1> serves USER<chain>.
        int chain = std::stoi(site_name.substr(bscan_site_prefix.size())) + 1;
        by_chain[chain] = bel;
    }
    return by_chain;
}

void XC7Packer::pack_cfg()
{
    log_info("Packing cfg...\n");
    dict<IdString, XFormRule> cfg_rules;
    cfg_rules[id_BSCANE2].new_type = id_BSCAN;
    cfg_rules[id_DCIRESET].new_type = id_DCIRESET_DCIRESET;
    cfg_rules[id_DNA_PORT].new_type = id_DNA_PORT_DNA_PORT;
    cfg_rules[id_EFUSE_USR].new_type = id_EFUSE_USR_EFUSE_USR;
    cfg_rules[id_ICAPE2].new_type = id_ICAP_ICAP;
    cfg_rules[id_FRAME_ECCE2].new_type = id_FRAME_ECC_FRAME_ECC;
    cfg_rules[id_STARTUPE2].new_type = id_STARTUP_STARTUP;
    // UltraScale+'s: its bel is STARTUP, as Vivado names it.
    cfg_rules[ctx->id("STARTUPE3")].new_type = ctx->id("STARTUP");
    cfg_rules[id_USR_ACCESSE2].new_type = id_USR_ACCESS_USR_ACCESS;
    generic_xform(cfg_rules);

    // UltraScale+'s ICAPE3: two bels in CONFIG_SITE, ICAP_TOP (default,
    // selected by CTL0[30]=0) and ICAP_BOT.
    const IdString id_ICAPE3 = ctx->id("ICAPE3");
    const IdString id_ICAP_TOP = ctx->id("ICAP_TOP");
    const IdString id_ICAP_BOT = ctx->id("ICAP_BOT");
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != id_ICAPE3)
            continue;
        bool use_bot = ci->attrs.count(id_BEL) && boost::contains(ci->attrs.at(id_BEL).as_string(), "ICAP_BOT");
        dict<IdString, XFormRule> icap_rule;
        icap_rule[id_ICAPE3].new_type = use_bot ? id_ICAP_BOT : id_ICAP_TOP;
        xform_cell(icap_rule, ci);
    }

    // UltraScale+'s STARTUP: disconnect constant inputs tied to their inactive
    // default rather than routing constants to the configuration block, but keep
    // GND on active-low tristate pins (*TS) so tied-0 output enables actually
    // drive CCLK/FCS_B/D[3:0] (undriven IMUX pins default to VCC = tristated).
    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type != ctx->id("STARTUP"))
            continue;
        std::vector<IdString> tied;
        for (auto &port : ci->ports) {
            if (port.second.type != PORT_IN || port.second.net == nullptr ||
                port.second.net->constant_value == IdString())
                continue;
            const std::string pname = port.first.str(ctx);
            const bool is_active_low_ts =
                    (pname == "USRCCLKTS" || pname == "FCSBTS" || pname == "USRDONETS" ||
                     boost::starts_with(pname, "DTS"));
            if (is_active_low_ts && port.second.net->constant_value == id_GND)
                continue;
            tied.push_back(port.first);
        }
        for (auto port : tied)
            ci->disconnectPort(port);
    }

    // Read once: which site serves which chain is a property of the device,
    // not of any one instance.
    dict<int, BelId> bscan_bel_for_chain = bscan_bels_by_chain();

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        if (ci->type == id_BSCAN) {
            int chain = int_or_default(ci->params, id_JTAG_CHAIN, 1);
            bool chain_in_range = chain >= 1 && chain <= 4;
            if (!chain_in_range)
                log_error("Instance '%s': Invalid JTAG_CHAIN number of '%d'. Allowed values are: 1-4.\n",
                          ci->name.c_str(ctx), chain);
            // Pin the instance to the site its chain selects, unless the
            // design pinned the bel itself.
            bool design_left_the_bel_unset = !ci->attrs.count(id_BEL) && ci->bel == BelId();
            if (design_left_the_bel_unset) {
                auto found = bscan_bel_for_chain.find(chain);
                bool device_has_no_site_for_this_chain = found == bscan_bel_for_chain.end();
                if (device_has_no_site_for_this_chain)
                    log_error("Instance '%s': this device has no BSCAN site for JTAG_CHAIN %d.\n",
                              ci->name.c_str(ctx), chain);
                BelId chain_bel = found->second;
                bool site_is_taken_by_another_cell = !ctx->checkBelAvail(chain_bel);
                if (site_is_taken_by_another_cell)
                    log_error("Instance '%s': site %s for JTAG_CHAIN %d is taken by '%s'.\n", ci->name.c_str(ctx),
                              ctx->nameOfBel(chain_bel), chain, ctx->nameOf(ctx->getBoundBelCell(chain_bel)));
                ctx->bindBel(chain_bel, ci, STRENGTH_LOCKED);
            }
        }
        // These configuration primitives each live in a single dedicated
        // site; the placer cannot discover that site on its own, so without
        // preplacement it aborts with "Unable to find legal placement for
        // cell".  (Port of nextpnr-xilinx d42d6c9b.)
        // A BSCAN is not one of them: it is bound to the site its JTAG_CHAIN
        // selects, above -- leaving it to take any free BSCAN site is the bug
        // that binding exists to prevent.
        bool is_single_site_config_primitive =
                ci->type.in(id_DCIRESET_DCIRESET, id_DNA_PORT_DNA_PORT, id_EFUSE_USR_EFUSE_USR, id_ICAP_ICAP,
                            id_FRAME_ECC_FRAME_ECC, id_STARTUP_STARTUP, id_USR_ACCESS_USR_ACCESS, id_ICAP_TOP,
                            id_ICAP_BOT);
        if (is_single_site_config_primitive)
            preplace_unique(ci);
    }
}


SiteIndex XC7Packer::get_gt_site(BelId pad_bel, IdString want)
{
    int tile = pad_bel.tile;
    const auto &sites = uarch->tile_extra_data(tile)->sites;
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        // A GT tile holds a COMMON site and a CHANNEL site, and both are
        // named GTxE2_something.  Match the site's KIND to the cell's type --
        // a GTXE2_CHANNEL belongs in a GTXE2_CHANNEL site -- rather than
        // taking the first GT-prefixed site and hoping.  That was harmless
        // while only a COMMON was ever placed this way; once a CHANNEL is
        // placed too, first-match is the wrong site.  The site name and the
        // cell type are the same spelling, which is what makes this exact
        // rather than a heuristic, and it does not depend on the order the
        // sites happen to be in.
        if (IdString(sites[i].name_prefix) != want)
            continue;
        return SiteIndex(tile, i);
    }
    // Not an error: a COMMON shares the reference clock pad's tile, but a
    // CHANNEL taking that clock directly (CPLL mode) sits in a tile of its
    // own, located by its own data pads.  The caller leaves it to the placer.
    return SiteIndex();
}

void XC7Packer::constrain_ibufds_gt_site(CellInfo *buf_cell, BelId pad_bel)
{
    // Port of nextpnr-xilinx constrain_ibufds_gt_site: the IBUFDS_GTE2 site
    // is hardwired to the GT pad pair it buffers (GTREFCLK0 = lower buffer,
    // GTREFCLK1 = upper), so compute the y from the pad's position among the
    // tile's four GT pads.
    //
    // Paired on the SITE coordinates, not the tile-relative ones.  rel_y is a
    // geometric row within the tile and does not run in the same order as the
    // sites' own numbering: in a GTX_COMMON the pad named IPAD_X0Y0 has
    // rel_y = 2, so pairing on rel_y sent the reference clock for pads Y0/Y1
    // through buffer Y1 -- the half the clock does not arrive at, which is a
    // transceiver with no reference clock and a PHY whose MMCMs never lock.
    // Pads and buffers are numbered together in their names, and that is the
    // pairing the silicon and Vivado both use.
    int tile = pad_bel.tile;
    const auto &sites = uarch->tile_extra_data(tile)->sites;
    // Find the pad's site by asking which site owns this bel, rather than by
    // reading the bel's own site index.  In a GTX_COMMON the two disagree: the
    // sites array is not ordered by coordinate (its IPADs run Y10, Y11, Y8,
    // Y9) and the back-pointer on a pad bel lands on the wrong entry, so the
    // pad for package pin AH8 -- IPAD_X2Y8, MGTREFCLK0 -- was read as
    // IPAD_X2Y10, MGTREFCLK1.  Everything downstream then picked the buffer
    // for the reference clock the board does not drive.
    SiteIndex pad_site;
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        bool site_holds_this_pad = uarch->get_site_bel(SiteIndex(tile, i), ctx->id("PAD")) == pad_bel;
        if (site_holds_this_pad) {
            pad_site = SiteIndex(tile, i);
            break;
        }
    }
    if (pad_site == SiteIndex())
        log_error("failed to find the site holding GT pad '%s'\n", ctx->nameOfBel(pad_bel));
    int32_t min_pad_y = INT_MAX, max_pad_y = 0, pad_y = -1;
    int32_t min_buf_y = INT_MAX, max_buf_y = 0, buf_x = -1;
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        const auto &s = sites[i];
        std::string name = IdString(s.name_prefix).str(ctx);
        if ((name == "IPAD")) {
            int32_t sy = s.site_y;
            if (sy < min_pad_y) min_pad_y = sy;
            if (max_pad_y < sy) max_pad_y = sy;
            if (i == pad_site.site) pad_y = sy;
        }
        if ((name == "IBUFDS_GTE2")) {
            int32_t sy = s.site_y;
            if (sy < min_buf_y) min_buf_y = sy;
            if (max_buf_y < sy) max_buf_y = sy;
            if (buf_x < 0) buf_x = s.site_x;
        }
    }
    if (pad_y < 0)
        log_error("failed to find IBUFDS_GTE2 site for pad '%s'\n", ctx->nameOfBel(pad_bel));
    NPNR_ASSERT(min_pad_y < max_pad_y);
    NPNR_ASSERT(min_buf_y < max_buf_y);
    NPNR_ASSERT(buf_x >= 0);

    int32_t rel_buf_y = (pad_y - min_pad_y) >> 1;
    int32_t buf_y = min_buf_y + rel_buf_y;


    SiteIndex buf_site;
    for (int32_t i = 0; i < int32_t(sites.ssize()); i++) {
        const auto &s = sites[i];
        std::string name = IdString(s.name_prefix).str(ctx);
        bool is_matching_refclk_buffer = name == "IBUFDS_GTE2" && s.site_x == buf_x && s.site_y == buf_y;
        if (is_matching_refclk_buffer) {
            buf_site = SiteIndex(tile, i);
            break;
        }
    }
    NPNR_ASSERT(buf_site != SiteIndex());
    BelId buf_bel = uarch->get_site_bel(buf_site, id_IBUFDS_GTE2);
    NPNR_ASSERT(buf_bel != BelId());
    ctx->bindBel(buf_bel, buf_cell, STRENGTH_LOCKED);
    buf_cell->params[ctx->id("_REL_BUF_Y")] = Property(rel_buf_y);
    log_info("    Constraining '%s' to site '%s'\n", buf_cell->name.c_str(ctx),
             uarch->get_site_name(buf_site).c_str(ctx));
}

void XC7Packer::constrain_gt(CellInfo *pad_cell, CellInfo *gt_cell)
{
    BelId pad_bel;
    if (pad_cell->attrs.count(id_BEL))
        pad_bel = ctx->getBelByNameStr(pad_cell->attrs.at(id_BEL).as_string());
    if (pad_bel == BelId())
        log_error("Pad cell %s has not been placed\n", pad_cell->name.c_str(ctx));

    if (gt_cell->bel != BelId()) {
        bool gt_placed_in_another_tile = gt_cell->bel.tile != pad_bel.tile;
        if (gt_placed_in_another_tile) {
            // A different tile is not automatically a conflict.  A reference
            // clock pad feeds an IBUFDS_GTE2 whose output is distributed to
            // transceivers across the quad, so sgmii_refclk_p legitimately
            // sits in one tile while the GTXE2_CHANNEL it clocks sits in
            // another -- and by the time this pad is reached, that channel has
            // already been placed by its own data pads.  Only complain if this
            // pad's tile actually offers a site for this cell type, which is
            // the case where the two placements really do disagree.  The
            // unplaced path below already reasons this way.
            bool pad_tile_has_no_site_for_gt = get_gt_site(pad_bel, gt_cell->type) == SiteIndex();
            if (pad_tile_has_no_site_for_gt) {
                log_info("    '%s' takes its reference clock from pad '%s' in another tile; "
                         "keeping its existing placement\n",
                         gt_cell->name.c_str(ctx), pad_cell->name.c_str(ctx));
                return;
            }
            log_error("Location of pad %s on tile %d conflicts with previous placement of %s on tile %d\n",
                      pad_cell->name.c_str(ctx), pad_bel.tile, gt_cell->name.c_str(ctx), gt_cell->bel.tile);
        }
        return;
    }
    SiteIndex gt_site = get_gt_site(pad_bel, gt_cell->type);
    if (gt_site == SiteIndex()) {
        // The reference clock reaches a transceiver that is not in this pad's
        // tile.  Pinning it here would be wrong even if a site existed; say so
        // and let the placer put it where its own pads require.
        log_info("    '%s' takes its reference clock from pad '%s' but sits in another tile; "
                 "leaving it to the placer\n",
                 gt_cell->name.c_str(ctx), pad_cell->name.c_str(ctx));
        return;
    }
    BelId gt_bel = uarch->get_site_bel(gt_site, gt_cell->type);
    NPNR_ASSERT(gt_bel != BelId());
    ctx->bindBel(gt_bel, gt_cell, STRENGTH_LOCKED);
    log_info("    Constraining '%s' to site '%s'\n", gt_cell->name.c_str(ctx),
             uarch->get_site_name(gt_site).c_str(ctx));
}

void XC7Packer::pack_gt()
{
    // Port of nextpnr-xilinx pack_gt_xc7.cc
    log_info("Packing Gigabit Transceivers..\n");

    if (boost::starts_with(ctx->args.device, "xcku")) {
        dict<IdString, XFormRule> us_rules;
        for (const auto &p : {std::make_pair("GTYE4_CHANNEL", "GTYE4_CHANNEL_GTYE4_CHANNEL"),
                              std::make_pair("GTYE4_COMMON", "GTYE4_COMMON_GTYE4_COMMON"),
                              std::make_pair("PCIE40E4", "PCIE40E4_PCIE40E4"),
                              std::make_pair("SYSMONE4", "SYSMONE4_SYSMONE4"),
                              std::make_pair("CMACE4", "CMACE4_BEL")}) {
            IdString src = ctx->id(p.first), dst = ctx->id(p.second);
            bool used = false;
            for (auto &cell : ctx->cells)
                used |= cell.second->type == src;
            if (used)
                us_rules[src].new_type = dst;
        }
        if (!us_rules.empty())
            generic_xform(us_rules, false);
        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            if (ci->type == id_IBUFDS_GTE4) {
                bool use0 = false;
                if (ci->attrs.count(id_BEL) && boost::contains(ci->attrs.at(id_BEL).as_string(), "IBUFDS0"))
                    use0 = true;
                else if (ci->attrs.count(ctx->id("REFCLK_INDEX")) &&
                         int_or_default(ci->attrs, ctx->id("REFCLK_INDEX"), 1) == 0)
                    use0 = true;
                ci->type = ctx->id(use0 ? "IBUFDS0_GTYE4" : "IBUFDS1_GTYE4");
                if (ci->ports.count(id_I))
                    ci->disconnectPort(id_I);
                if (ci->ports.count(id_IB))
                    ci->disconnectPort(id_IB);
            }
        }
        // A channel's GTREFCLK0 (or common's GTREFCLK00/GTREFCLK01) reaches
        // only the quad's IBUFDS0, GTREFCLK1 (or GTREFCLK10/GTREFCLK11) only
        // its IBUFDS1. A reference clock on the other one goes to the other pin,
        // the PLL's select left as the design gives it: Vivado places the PCIe
        // core's GTREFCLK0 on the bel's GTREFCLK1 so, and that link trains.
        {
            const IdString id_ch = ctx->id("GTYE4_CHANNEL_GTYE4_CHANNEL");
            const IdString id_cm = ctx->id("GTYE4_COMMON_GTYE4_COMMON");
            const IdString id_b0 = ctx->id("IBUFDS0_GTYE4"), id_b1 = ctx->id("IBUFDS1_GTYE4");
            auto swap_refclk_pair = [&](CellInfo *ci, IdString r0, IdString r1) {
                for (auto [from, to, other] : {std::make_tuple(r0, r1, id_b1), std::make_tuple(r1, r0, id_b0)}) {
                    NetInfo *net = ci->getPort(from);
                    const bool driven_by_the_other_buffer =
                            net != nullptr && net->driver.cell != nullptr && net->driver.cell->type == other;
                    // The pin it moves to is free when it carries nothing or a
                    // constant (the design ties the unused reference clocks).
                    NetInfo *there = ci->getPort(to);
                    const bool to_is_free = there == nullptr || there->driver.cell == nullptr ||
                                            there->driver.cell->type.in(id_GND, id_VCC, id_PSEUDO_GND, id_PSEUDO_VCC);
                    if (!driven_by_the_other_buffer || !to_is_free)
                        continue;
                    if (there != nullptr)
                        ci->disconnectPort(to);
                    log_info("    %s: %s on %s, the pin %s reaches\n", ci->name.c_str(ctx), net->name.c_str(ctx),
                             to.c_str(ctx), other.c_str(ctx));
                    ci->disconnectPort(from);
                    if (!ci->ports.count(to))
                        ci->addInput(to);
                    ci->connectPort(to, net);
                    break;
                }
            };
            for (auto &cell : ctx->cells) {
                CellInfo *ci = cell.second.get();
                if (ci->type == id_ch) {
                    swap_refclk_pair(ci, ctx->id("GTREFCLK0"), ctx->id("GTREFCLK1"));
                } else if (ci->type == id_cm) {
                    swap_refclk_pair(ci, ctx->id("GTREFCLK00"), ctx->id("GTREFCLK10"));
                    swap_refclk_pair(ci, ctx->id("GTREFCLK01"), ctx->id("GTREFCLK11"));
                }
            }
        }
        // A BUFG_GT's CE and CLR are driven only by a BUFG_GT_SYNC: the site's
        // CE and RST_PRE_OPTINV take the SYNC's CE_OUT and RST_OUT, nothing
        // else. A design that drives them itself gets a SYNC in between, one
        // for each clock and pair of controls, as Vivado puts one in.
        {
            const IdString id_bgt = ctx->id("BUFG_GT_BUFG_GT"), id_sync = ctx->id("BUFG_GT_BUFG_GT_SYNC");
            const IdString id_cesync = ctx->id("CESYNC"), id_clrsync = ctx->id("CLRSYNC");
            auto from_a_sync = [&](NetInfo *net, IdString port) {
                return net != nullptr && net->driver.cell != nullptr && net->driver.cell->type == id_sync &&
                       net->driver.port == port;
            };
            dict<std::tuple<IdString, IdString, IdString>, CellInfo *> syncs;
            dict<IdString, CellInfo *> sync_of_clock;
            // A BUFG_GT whose CEMASK and CLRMASK are both tied high ignores its
            // CE and CLR: it shares any SYNC of its clock, as Vivado has it,
            // so the ones that use theirs go first.
            const IdString vcc_net = ctx->id("$PACKER_VCC_NET");
            auto masked = [&](CellInfo *ci) {
                NetInfo *cm = ci->getPort(ctx->id("CEMASK")), *rm = ci->getPort(ctx->id("CLRMASK"));
                return cm != nullptr && rm != nullptr && cm->name == vcc_net && rm->name == vcc_net;
            };
            std::vector<CellInfo *> bufgs;
            for (auto &cell : ctx->cells)
                if (cell.second->type == id_bgt)
                    bufgs.push_back(cell.second.get());
            std::stable_partition(bufgs.begin(), bufgs.end(), [&](CellInfo *ci) { return !masked(ci); });
            for (auto &cell : ctx->cells) {
                CellInfo *s = cell.second.get();
                if (s->type == id_sync && s->getPort(id_CLK) != nullptr)
                    sync_of_clock.emplace(s->getPort(id_CLK)->name, s);
            }
            for (CellInfo *ci : bufgs) {
                NetInfo *i = ci->getPort(id_I), *ce = ci->getPort(id_CE), *clr = ci->getPort(id_CLR);
                if (i == nullptr || (ce == nullptr && clr == nullptr))
                    continue;
                if (from_a_sync(ce, id_cesync) && from_a_sync(clr, id_clrsync))
                    continue;
                auto key = std::make_tuple(i->name, ce ? ce->name : IdString(), clr ? clr->name : IdString());
                CellInfo *sync = nullptr;
                auto found = syncs.find(key);
                auto shared = sync_of_clock.find(i->name);
                if (found != syncs.end()) {
                    sync = found->second;
                } else if (masked(ci) && shared != sync_of_clock.end()) {
                    sync = shared->second;
                    log_info("    %s ignores its CE and CLR: it shares BUFG_GT_SYNC %s\n", ci->name.c_str(ctx),
                             sync->name.c_str(ctx));
                } else {
                    sync = ctx->createCell(ctx->idf("%s$sync", ci->name.c_str(ctx)), id_sync);
                    for (IdString p : {id_CLK, id_CE, id_CLR})
                        sync->addInput(p);
                    sync->addOutput(id_cesync);
                    sync->addOutput(id_clrsync);
                    sync->connectPort(id_CLK, i);
                    sync->connectPort(id_CE, ce ? ce : ctx->nets.at(ctx->id("$PACKER_VCC_NET")).get());
                    sync->connectPort(id_CLR, clr ? clr : ctx->nets.at(ctx->id("$PACKER_GND_NET")).get());
                    sync->connectPort(id_cesync, ctx->createNet(ctx->idf("%s$cesync", sync->name.c_str(ctx))));
                    sync->connectPort(id_clrsync, ctx->createNet(ctx->idf("%s$clrsync", sync->name.c_str(ctx))));
                    syncs[key] = sync;
                    sync_of_clock.emplace(i->name, sync);
                    log_info("    BUFG_GT_SYNC %s for %s's CE and CLR\n", sync->name.c_str(ctx), ci->name.c_str(ctx));
                }
                ci->disconnectPort(id_CE);
                ci->disconnectPort(id_CLR);
                ci->connectPort(id_CE, sync->getPort(id_cesync));
                ci->connectPort(id_CLR, sync->getPort(id_clrsync));
            }
        }
        // Apply LOC constraints on UltraScale+ GT/PCIE4/BUFG_GT cells first,
        // then preplace BUFG_GT_SYNC and BUFG_GT onto sites reachable from
        // their driving GTYE4_CHANNEL/IBUFDS_GTE4 clock output.
        const pool<IdString> gt_types{
                ctx->id("GTYE4_CHANNEL_GTYE4_CHANNEL"), ctx->id("GTYE4_COMMON_GTYE4_COMMON"),
                ctx->id("PCIE40E4_PCIE40E4"),           ctx->id("IBUFDS0_GTYE4"),
                ctx->id("IBUFDS1_GTYE4"),               ctx->id("BUFG_GT_BUFG_GT"),
                ctx->id("BUFG_GT_BUFG_GT_SYNC"),        ctx->id("SYSMONE4_SYSMONE4"),
                ctx->id("CMACE4_BEL")};
        bool any_gt_loc = std::any_of(ctx->cells.begin(), ctx->cells.end(), [&](const auto &cell) {
            return gt_types.count(cell.second->type) && cell.second->attrs.count(id_LOC);
        });
        if (any_gt_loc)
            uarch->apply_loc_constraints(gt_types);
        // Pre-place any singleton hard block (e.g. CMACE4, SYSMONE4, PCIE40E4 on xcku3p)
        // so analytic placement anchors connected fabric cells next to its true tile
        // rather than floating it to the chip center and snapping it away at legalisation.
        for (auto &cell : ctx->cells) {
            CellInfo *ci = cell.second.get();
            if (ci->bel != BelId() || !gt_types.count(ci->type))
                continue;
            BelId only_bel;
            int matches = 0;
            for (BelId bel : ctx->getBels()) {
                if (ctx->getBelType(bel) == ci->type) {
                    only_bel = bel;
                    if (++matches > 1)
                        break;
                }
            }
            if (matches == 1 && ctx->checkBelAvail(only_bel))
                ctx->bindBel(only_bel, ci, STRENGTH_FIXED);
        }
        const IdString id_bufg_gt_sync = ctx->id("BUFG_GT_BUFG_GT_SYNC");
        const IdString id_bufg_gt = ctx->id("BUFG_GT_BUFG_GT");
        bool did = false;
        do {
            did = false;
            for (auto &cell : ctx->cells) {
                CellInfo *ci = cell.second.get();
                if (ci->bel != BelId())
                    continue;
                if (ci->type == id_bufg_gt_sync)
                    did |= try_preplace(ci, id_CLK);
                else if (ci->type == id_bufg_gt)
                    did |= try_preplace(ci, id_I);
            }
        } while (did);
        return;
    }

    for (auto &cell : ctx->cells) {
        CellInfo *ci = cell.second.get();
        bool is_gt_common = ci->type == id_GTPE2_COMMON || ci->type == id_GTXE2_COMMON;
        bool is_gt_channel = ci->type == id_GTPE2_CHANNEL || ci->type == id_GTXE2_CHANNEL;

        if (is_gt_common) {
            const IdString refclk0_used_attr = ctx->id("_GTREFCLK0_USED"),
                           refclk1_used_attr = ctx->id("_GTREFCLK1_USED");
            bool refclk0_used = false, refclk1_used = false;
            bool is_gtp = ci->type == id_GTPE2_COMMON;
            std::vector<std::pair<IdString, IdString>> to_rename;

            fold_inverter(ci, "DRPCLK");
            if (is_gtp) {
                fold_inverter(ci, "PLL0LOCKDETCLK");
                fold_inverter(ci, "PLL1LOCKDETCLK");
            } else {
                fold_inverter(ci, "QPLLLOCKDETCLK");
            }

            for (auto &port : ci->ports) {
                std::string port_name = port.first.str(ctx);
                NetInfo *port_net = port.second.net;
                bool used = port_net != nullptr && port_net->name != ctx->id("$PACKER_VCC_NET") &&
                            port_net->name != ctx->id("$PACKER_GND_NET");
                bool internal_refclk = false;

                if (port_name == "DRPCLK") {
                    ci->params[ctx->id("_DRPCLK_USED")] = Property(used);
                } else if (boost::starts_with(port_name, "GTREFCLK")) {
                    if (port_net == nullptr)
                        continue;
                    CellInfo *driver = port_net->driver.cell;
                    if (driver == nullptr)
                        log_error("Port %s connected to net %s has no driver!\n", port_name.c_str(),
                                  port_net->name.c_str(ctx));
                    bool refclk_tied_to_constant =
                            !used || driver->type == id_PSEUDO_GND || driver->type == id_PSEUDO_VCC;
                    if (refclk_tied_to_constant) {
                        // unused, not a clock
                        ci->disconnectPort(port.first);
                        continue;
                    }
                    if (driver->type != id_IBUFDS_GTE2) {
                        if (driver->type != id_BUFGCTRL)
                            log_error("%s COMMON GTREFCLK connected to unsupported cell type %s\n",
                                      is_gtp ? "GTPE2" : "GTXE2", driver->type.c_str(ctx));
                        // Vivado internally always connects to GTGREFCLK0
                        auto gtg_port = is_gtp ? id_GTGREFCLK0 : id_GTGREFCLK;
                        log_warning("Internal REFCLK is used for instance '%s', which is not recommended. "
                                    "Connecting refclock to port %s instead.\n",
                                    ci->name.c_str(ctx), gtg_port.c_str(ctx));
                        to_rename.emplace_back(port.first, gtg_port);
                        internal_refclk = true;
                        ci->params[ctx->id("_GTGREFCLK_USED")] = Property(1, 1);
                    } else { // driver is IBUFDS_GTE2
                        if (used) {
                            int64_t rel_buf_y = ci->params.count(ctx->id("_REL_BUF_Y"))
                                                        ? 0
                                                        : int_or_default(driver->params, ctx->id("_REL_BUF_Y"), 0);
                            // GTREFCLK0 is hardwired to the lower IBUFDS_GTE2,
                            // GTREFCLK1 to the upper: disconnect (no routing
                            // needed) and mark the used input
                            ci->disconnectPort(port.first);
                            if (rel_buf_y == 1) {
                                refclk1_used = true;
                                ci->params[refclk1_used_attr] = Property(1, 1);
                            } else {
                                refclk0_used = true;
                                ci->params[refclk0_used_attr] = Property(1, 1);
                            }
                            continue;
                        }
                    }
                    if (!internal_refclk) {
                        if (boost::ends_with(port_name, "0")) {
                            refclk0_used = used;
                            ci->params[refclk0_used_attr] = Property(used);
                        } else {
                            refclk1_used = used;
                            ci->params[refclk1_used_attr] = Property(used);
                        }
                    }
                }
            }
            for (auto [from, to] : to_rename)
                ci->renamePort(from, to);
            ci->params[ctx->id("_BOTH_GTREFCLK_USED")] = Property(refclk0_used && refclk1_used);
        } else if (is_gt_channel) {
            bool is_gtp = ci->type == id_GTPE2_CHANNEL;
            for (auto p : {"CLKRSVD0", "CLKRSVD1", "CPLLLOCKDETCLK", "DMONITORCLK", "DRPCLK", "GTGREFCLK",
                           "PMASCANCLK0", "PMASCANCLK1", "PMASCANCLK2", "PMASCANCLK3", "QPLLLOCKDETCLK", "RXUSRCLK",
                           "RXUSRCLK2", "SCANCLK", "SIGVALIDCLK", "TSTCLK0", "TSTCLK1", "TXPHDLYTSTCLK", "TXUSRCLK",
                           "TXUSRCLK2"})
                fold_inverter(ci, p);

            // Collect bracket-named ports first to avoid iterator
            // invalidation when renamePort erases+inserts
            std::vector<std::pair<IdString, IdString>> to_rename;
            for (auto &port : ci->ports) {
                std::string port_name = port.first.str(ctx);
                NetInfo *net = ci->getPort(port.first);

                bool is_pll_clock_port = boost::starts_with(port_name, "PLL") && boost::ends_with(port_name, "CLK");
                bool is_refclk_or_qpll_port =
                        boost::contains(port_name, "REFCLK") || boost::starts_with(port_name, "QPLL");
                bool is_clock_status_port =
                        boost::contains(port_name, "CLKMONITOR") || boost::contains(port_name, "CLKLOST");
                bool is_hardwired_clock_input =
                        net != nullptr && (is_pll_clock_port || is_refclk_or_qpll_port) && !is_clock_status_port;
                if (is_hardwired_clock_input) {
                    bool tied_to_constant_net =
                            net->name == ctx->id("$PACKER_GND_NET") || net->name == ctx->id("$PACKER_VCC_NET");
                    if (tied_to_constant_net) {
                        ci->disconnectPort(port.first);
                        continue;
                    }
                    CellInfo *driver = net->driver.cell;
                    bool has_no_real_driver =
                            driver == nullptr || driver->type == id_PSEUDO_GND || driver->type == id_PSEUDO_VCC;
                    if (has_no_real_driver) {
                        ci->disconnectPort(port.first);
                        continue;
                    }
                    IdString common_type = is_gtp ? id_GTPE2_COMMON : id_GTXE2_COMMON;
                    // GTX CPLL mode: GTXE2_CHANNEL.GTREFCLK* may be driven
                    // directly by IBUFDS_GTE2 (no COMMON in the design)
                    bool driven_by_common_or_refclk_buffer =
                            driver->type == common_type || driver->type == id_IBUFDS_GTE2;
                    if (!driven_by_common_or_refclk_buffer)
                        log_error("The clock port '%s' of the %s instance %s can only be driven by the clock "
                                  "outputs of a %s or an IBUFDS_GTE2 instance, but not %s\n",
                                  port_name.c_str(), is_gtp ? "GTPE2_CHANNEL" : "GTXE2_CHANNEL",
                                  ci->name.c_str(ctx), common_type.c_str(ctx), driver->type.c_str(ctx));
                    if (driver->type == common_type) {
                        auto drv_port = net->driver.port.str(ctx);
                        auto port_prefix = port_name.substr(0, 4);
                        auto port_suffix = port_name.substr(4);
                        bool driver_port_matches =
                                boost::starts_with(drv_port, port_prefix) && boost::ends_with(drv_port, port_suffix);
                        if (!driver_port_matches)
                            log_error("The port %s of a %s instance can only be connected to the port %sOUT%s "
                                      "of a %s instance, but not to %s.\n",
                                      port_name.c_str(), is_gtp ? "GTPE2_CHANNEL" : "GTXE2_CHANNEL",
                                      port_prefix.c_str(), port_suffix.c_str(), common_type.c_str(ctx),
                                      drv_port.c_str());
                    }
                    bool used = net->name != ctx->id("$PACKER_VCC_NET") && net->name != ctx->id("$PACKER_GND_NET");
                    bool refclk0_used = used && port_name == "GTREFCLK0";
                    bool refclk1_used = used && port_name == "GTREFCLK1";
                    if (refclk0_used)
                        ci->params[ctx->id("_GTREFCLK0_USED")] = Property(1, 1);
                    if (refclk1_used)
                        ci->params[ctx->id("_GTREFCLK1_USED")] = Property(1, 1);
                    // hardwired; disconnect
                    ci->disconnectPort(port.first);
                }
                bool port_name_has_brackets = boost::contains(port_name, "[") && boost::contains(port_name, "]");
                if (port_name_has_brackets) {
                    std::string new_port_name = port_name;
                    boost::replace_all(new_port_name, "[", "");
                    boost::replace_all(new_port_name, "]", "");
                    to_rename.emplace_back(ctx->id(port_name), ctx->id(new_port_name));
                }
            }
            for (auto &pr : to_rename)
                ci->renamePort(pr.first, pr.second);
        }
    }
}

NEXTPNR_NAMESPACE_END
