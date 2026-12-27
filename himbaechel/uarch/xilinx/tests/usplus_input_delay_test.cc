/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2026  nextpnr contributors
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

#include <string>
#include "command.h"
#include "gtest/gtest.h"
#include "nextpnr.h"
#include "uarch/xilinx/xilinx.h"

#define HIMBAECHEL_CONSTIDS "uarch/xilinx/constids.inc"
#include "himbaechel_constids.h"

USING_NEXTPNR_NAMESPACE

// XilinxImpl::is_pip_unavail sends an UltraScale+ PCIe block's inputs, and a
// GT's DRP inputs, through the INT_INTF tile's DELAYWIRE instead of the direct
// IMUX -> IMUXOUT pip.
//
// On the synthetic chipdb of tests/usplus_synthetic_chipdb.py: in each of
// INT_INTF_L_PCIE4, INT_INTF_R_PCIE4, INT_INTF_R_TERM_GT and INT_INTF_L_IO,
// IMUX<n> reaches IMUXOUT<n> directly or through DELAYWIRE<n> (n = 0..3).
// In INT_INTF_R_TERM_GT, IMUXOUT0..3 feed a GTYE4_CHANNEL's DRPADDR0, DRPDI0,
// DRPEN and TXDATA0.
class XilinxUsplusInputDelayTest : public ::testing::Test
{
  protected:
    virtual void SetUp()
    {
        init_share_dirname();
        chipArgs.chipdb_override = proc_share_dirname() + "himbaechel/xilinx/chipdb-usplus-synthetic.bin";
        chipArgs.device = "xcku3p";
        ctx = new Context(chipArgs);
        ctx->uarch->init(ctx);
        ctx->late_init();
    }

    virtual void TearDown() { delete ctx; }

    // The pip src -> dst of the tile of the given type, by wire name
    PipId pip(const std::string &tile_type, const std::string &src, const std::string &dst) const
    {
        for (int tile = 0; tile < ctx->chip_info->tile_insts.ssize(); tile++) {
            const auto &tt = ctx->chip_info->tile_types[ctx->chip_info->tile_insts[tile].type];
            if (IdString(tt.type_name).str(ctx) != tile_type)
                continue;
            for (int i = 0; i < tt.pips.ssize(); i++) {
                const auto &pd = tt.pips[i];
                if (IdString(tt.wires[pd.src_wire].name).str(ctx) == src &&
                    IdString(tt.wires[pd.dst_wire].name).str(ctx) == dst)
                    return PipId(tile, i);
            }
        }
        return PipId();
    }

    PipId direct(const std::string &tile_type, int n) const
    {
        return pip(tile_type, "IMUX" + std::to_string(n), "IMUXOUT" + std::to_string(n));
    }

    // Both legs of the way through the delay are open.
    void expect_delay_open(const std::string &tile_type, int n) const
    {
        const std::string sn = std::to_string(n);
        PipId into_delay = pip(tile_type, "IMUX" + sn, "DELAYWIRE" + sn);
        PipId out_of_delay = pip(tile_type, "DELAYWIRE" + sn, "IMUXOUT" + sn);
        ASSERT_NE(into_delay, PipId());
        ASSERT_NE(out_of_delay, PipId());
        EXPECT_TRUE(ctx->checkPipAvail(into_delay)) << tile_type << " IMUX" << n << " -> DELAYWIRE" << n;
        EXPECT_TRUE(ctx->checkPipAvail(out_of_delay)) << tile_type << " DELAYWIRE" << n << " -> IMUXOUT" << n;
    }

    ArchArgs chipArgs;
    Context *ctx;
};

// Every PCIe input takes the DELAYWIRE: the direct pip is refused, the delay is open.
TEST_F(XilinxUsplusInputDelayTest, pcie4_inputs_take_the_delaywire)
{
    for (const char *tile_type : {"INT_INTF_L_PCIE4", "INT_INTF_R_PCIE4"}) {
        for (int n = 0; n < 4; n++) {
            PipId p = direct(tile_type, n);
            ASSERT_NE(p, PipId()) << tile_type << " IMUX" << n << " -> IMUXOUT" << n;
            EXPECT_FALSE(ctx->checkPipAvail(p)) << tile_type << " IMUX" << n << " -> IMUXOUT" << n;
            expect_delay_open(tile_type, n);
        }
    }
}

// In INT_INTF_R_TERM_GT only the GT's DRP inputs (IMUXOUT0..2) take the
// DELAYWIRE; its other input (IMUXOUT3, TXDATA0) keeps the direct pip.
TEST_F(XilinxUsplusInputDelayTest, term_gt_delays_only_drp_inputs)
{
    for (int n = 0; n < 3; n++) {
        PipId p = direct("INT_INTF_R_TERM_GT", n);
        ASSERT_NE(p, PipId());
        EXPECT_FALSE(ctx->checkPipAvail(p)) << "DRP input IMUXOUT" << n;
        expect_delay_open("INT_INTF_R_TERM_GT", n);
    }
    PipId txdata = direct("INT_INTF_R_TERM_GT", 3);
    ASSERT_NE(txdata, PipId());
    EXPECT_TRUE(ctx->checkPipAvail(txdata)) << "non-DRP input IMUXOUT3";
}

// The rule is for those tile types alone: another INT_INTF tile keeps its direct pips.
TEST_F(XilinxUsplusInputDelayTest, other_int_intf_tiles_keep_the_direct_pip)
{
    for (int n = 0; n < 4; n++) {
        PipId p = direct("INT_INTF_L_IO", n);
        ASSERT_NE(p, PipId());
        EXPECT_TRUE(ctx->checkPipAvail(p)) << "INT_INTF_L_IO IMUX" << n << " -> IMUXOUT" << n;
    }
}
