#!/usr/bin/env python3
# A tiny synthetic "xcku3p" chipdb for the xilinx unit tests: a handful of
# UltraScale+ INT_INTF tiles, each with a few IMUX inputs that reach their
# IMUXOUT either directly or through a DELAYWIRE, and one GTYE4_CHANNEL bel
# whose DRP and data inputs hang off an INT_INTF_R_TERM_GT tile.
#
# It is made from the same structures as gen/xilinx_gen.py, so the uarch loads
# it like a real chipdb, but it needs no device database: the tests that use
# it run for anyone.  The tile, wire and bel names are the ones the code under
# test matches on; nothing else of the real part is modelled.
#
#   usplus_synthetic_chipdb.py --bba <out.bba>

import argparse
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "gen"))
sys.path.insert(0, os.path.join(HERE, "..", "..", ".."))

from himbaechel_dbgen.chip import BEL_FLAG_GLOBAL, BEL_FLAG_HIDDEN, Chip, PinType, TimingValue
from xilinx_gen import BelExtraData, PipClass, PipExtraData, SiteInst, TileExtraData

# Inputs per INT_INTF tile (one per GT input below): IMUX<n> -> IMUXOUT<n> directly, or
# IMUX<n> -> DELAYWIRE<n> -> IMUXOUT<n>.
INPUTS = 5

# The GT's inputs on the INT_INTF_R_TERM_GT tile, IMUXOUT<n> in order: the
# DRP ones (one of each kind is_gt_drp_input knows) must take the delay, the
# other keeps the direct pip.
GT_INPUTS = ["DRPADDR0", "DRPDI0", "DRPEN", "DRPWE", "TXDATA0"]

# x -> tile type, all on row 0; x = 0 is the corner with the constant bels.
TILES = ["NULL_CORNER", "INT_INTF_L_PCIE4", "INT_INTF_R_PCIE4", "INT_INTF_R_TERM_GT", "INT_INTF_L_IO"]


def add_pip(ch, tt, src, dst, pip_class=PipClass.TILE_ROUTING, site_key=-1, bel_name="", pip_config=0):
    pip = tt.create_pip(src, dst, "SITE_NULL")
    pip.flags = pip_class.value
    pip.extra_data = PipExtraData(site_key=site_key, bel_name=ch.strs.id(bel_name), pip_config=pip_config)


def corner(ch):
    tt = ch.create_tile_type("NULL_CORNER")
    tt.create_wire("GND", "GND", const_value="GND")
    tt.create_wire("VCC", "VCC", const_value="VCC")
    for z, (name, wire) in enumerate((("PSEUDO_GND", "GND"), ("PSEUDO_VCC", "VCC"))):
        bel = tt.create_bel(name, name, z=z)
        bel.site = -1
        bel.extra_data = BelExtraData(name_in_site=ch.strs.id(name))
        bel.flags |= BEL_FLAG_GLOBAL | BEL_FLAG_HIDDEN
        tt.add_bel_pin(bel, "Y", wire, PinType.OUTPUT)


def int_intf(ch, name, with_gt=False):
    tt = ch.create_tile_type(name)
    for n in range(INPUTS):
        for wire, intent in ((f"IMUX{n}", "NODE_PINFEED"), (f"DELAYWIRE{n}", "NODE_INT_INTERFACE"),
                             (f"IMUXOUT{n}", "NODE_INT_INTERFACE")):
            tt.create_wire(wire, intent).flags = -1
        add_pip(ch, tt, f"IMUX{n}", f"IMUXOUT{n}")
        add_pip(ch, tt, f"IMUX{n}", f"DELAYWIRE{n}")
        add_pip(ch, tt, f"DELAYWIRE{n}", f"IMUXOUT{n}")
    if not with_gt:
        return
    # GTYE4_CHANNEL_X0Y0: site wire <pin> fed from IMUXOUT<n> by a site entrance.
    site_key = 0 << 8
    bel = tt.create_bel("GTYE4_CHANNEL.GTYE4_CHANNEL", "GTYE4_CHANNEL_GTYE4_CHANNEL", z=0)
    bel.site = site_key
    bel.extra_data = BelExtraData(name_in_site=ch.strs.id("GTYE4_CHANNEL"))
    for n, pin in enumerate(GT_INPUTS):
        site_wire = f"GTYE4_CHANNEL.{pin}"
        tt.create_wire(site_wire, "INTENT_SITE_WIRE").flags = 0
        tt.add_bel_pin(bel, pin, site_wire, PinType.INPUT)
        add_pip(ch, tt, f"IMUXOUT{n}", site_wire, pip_class=PipClass.SITE_ENTRANCE)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bba", required=True)
    args = parser.parse_args()

    ch = Chip("xilinx", "xcku3p", len(TILES), 1)
    ch.strs.read_constids(os.path.join(HERE, "..", "constids.inc"))
    ch.set_speed_grades(["DEFAULT"])
    ch.timing.set_pip_class("DEFAULT", "SITE_NULL", delay=TimingValue(20))

    corner(ch)
    for tile_type in TILES[1:]:
        int_intf(ch, tile_type, with_gt=tile_type == "INT_INTF_R_TERM_GT")
    for x, tile_type in enumerate(TILES):
        ti = ch.set_tile_type(x, 0, tile_type)
        prefix = "NULL" if tile_type == "NULL_CORNER" else tile_type
        ti.extra_data = TileExtraData(ch.strs.id(prefix), x, 0)
        if tile_type == "INT_INTF_R_TERM_GT":
            ti.extra_data.sites.append(SiteInst(name_prefix=ch.strs.id("GTYE4_CHANNEL_"), site_x=0, site_y=0,
                                                rel_x=0, rel_y=0, int_x=x, int_y=0,
                                                variants=[ch.strs.id("GTYE4_CHANNEL")]))
    ch.write_bba(args.bba)


if __name__ == "__main__":
    main()
