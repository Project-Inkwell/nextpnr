"""Delays for every speed grade from a timing directory (`--timing`), in
place of X-Ray's one set. It is laid out as X-Ray's database is, one
directory per grade, named by the part's suffix (`1`, `2L`):

- `tile_type_<type>.json`: `pips`, each `src_wire`, `dst_wire`,
  `src_to_dst.delay` and `.in_cap` (a pip both ways is two), and `wires`,
  each `delay` and `res` -- a wire's delay is new to X-Ray's layout: a
  node's delay and res are its wires' summed.
- `timings/<site type>.sdf`: each cell type on a bel (`INSTANCE <site
  type>/<bel>`), its `IOPATH`s and `SETUPHOLD`s; and the site itself
  (`INSTANCE <site type>`): the way into a bel pin (`PORT`), out of one
  (`DEVICE`), and from one to another inside the site (`INTERCONNECT`).

Delays are in ns, as X-Ray writes them: in JSON `[fast min, fast max, slow
min, slow max]`, in SDF `(fast min::fast max)(slow min::slow max)` and a
check's one value `(fast min::slow max)`. A delay is a sum of terms along a
path: a pip's, its destination node's, and the ways into and out of bel
pins; and a node's load, as X-Ray's RC: its res (ohms) / 2 times the in_cap
(femtofarads) of the pips bound out of it.
"""
import itertools
import json
import os
import re
from collections import defaultdict

import parse_sdf
from himbaechel_dbgen.chip import ClockEdge, TimingValue

# The cell types the packer makes, each timed as these cell types on these
# bels are: the first that has an arc gives it. A LUT's output is
# combinational; a LUT-RAM's or a shift register's is clocked too, and those
# cells take the variant named after the packer's attribute (X_LUT_AS_DRAM,
# X_LUT_AS_SRL; assign_cell_tags in xilinx.cc).
LUT = ("LUT6", "SLICEL/A6LUT")
LUT5 = ("LUT5", "SLICEL/A5LUT")
RAM = ("RAMD64E", "SLICEM/A6LUT")
RAM32 = [("RAMD32", "SLICEM/A5LUT"), ("RAMD32", "SLICEM/A6LUT")]
SRL = ("SRLC32E", "SLICEM/A6LUT")
COMB_CELLS = {
    "F7MUX": ("MUXF7",),
    "F8MUX": ("MUXF8",),
    "F9MUX": ("MUXF9",),
    "IOB_INBUF": ("INBUF",),
    "IOB_IBUFCTRL": ("IBUFCTRL",),
    "IOB_OUTBUF": ("OBUF", "OBUFT"),
}
CLOCK_BUFFERS = {
    "BUFCE_BUFCE": ("BUFGCE", "BUFGCE/BUFCE"),
    "BUFGCE_DIV_BUFGCE_DIV": ("BUFGCE_DIV", "BUFGCE_DIV/BUFGCE_DIV"),
    "BUFGCTRL": ("BUFGCTRL", "BUFGCTRL/BUFGCTRL"),
}
CELLS = {
    "SLICE_LUTX": ([LUT, LUT5, RAM, SRL, *RAM32], False),
    "X_LUT_AS_DRAM": ([LUT, RAM, *RAM32], True),
    "X_LUT_AS_SRL": ([LUT, SRL], True),
    "SLICE_FFX": ([("FDRE", "SLICEL/AFF")], True),
    "CARRY4": ([("CARRY4", "SLICEL/CARRY4")], True),
    "CARRY8": ([("CARRY8", "SLICEL/CARRY8")], True),
    "SELMUX2_1": ([("MUXF7", "SLICEL/F7AMUX")], True),
    # The hard blocks, where the directory times them: their clock-to-outs and
    # checks at the fabric's pins.
    "GTYE4_CHANNEL_GTYE4_CHANNEL": ([("GTYE4_CHANNEL", "GTYE4_CHANNEL/GTYE4_CHANNEL")], True),
    "PCIE40E4_PCIE40E4": ([("PCIE40E4", "PCIE40E4/PCIE40E4")], True),
    "BEL_URAM288": ([("URAM288", "URAM288/URAM_288K_INST")], True),
    "DSP_ALU": ([("DSP_ALU", "DSP48E2/DSP_ALU")], True),
    "DSP_A_B_DATA": ([("DSP_A_B_DATA", "DSP48E2/DSP_A_B_DATA")], True),
    "DSP_C_DATA": ([("DSP_C_DATA", "DSP48E2/DSP_C_DATA")], True),
    "DSP_MULTIPLIER": ([("DSP_MULTIPLIER", "DSP48E2/DSP_MULTIPLIER")], True),
    "DSP_M_DATA": ([("DSP_M_DATA", "DSP48E2/DSP_M_DATA")], True),
    "DSP_OUTPUT": ([("DSP_OUTPUT", "DSP48E2/DSP_OUTPUT")], True),
    "DSP_PREADD": ([("DSP_PREADD", "DSP48E2/DSP_PREADD")], True),
    "DSP_PREADD_DATA": ([("DSP_PREADD_DATA", "DSP48E2/DSP_PREADD_DATA")], True),
}
# Block RAM, a variant per write and read mode (true or simple dual port)
# and per port's WRITE_MODE; the directory times the write modes alike.
# A cell port the bel names otherwise: UltraScale+ calls a flip-flop's clock
# CLK, which the packer's flip-flop calls CK (as 7-series' bels do).
RENAMED = {"SLICE_FFX": {"CLK": "CK"}}

BRAMS = {"RAMB18E1_RAMB18E1": ("RAMB18E1", "RAMB18E1/RAMB18E1"), "RAMB36E1_RAMB36E1": ("RAMB36E1", "RAMB36E1/RAMB36E1"),
         # UltraScale+: a RAMB18E2 is timed as the lower half's (RAMB180) bel
         "RAMB18E2_RAMB18E2": ("RAMB18E2", "RAMB180/RAMB18E2_L"), "RAMB36E2_RAMB36E2": ("RAMB36E2", "RAMB36/RAMB36E2")}
WRITE_MODES = ("NC", "RF", "WF")

EDGES = {"posedge": ClockEdge.RISING, "negedge": ClockEdge.FALLING}

# A site pip's delay without --timing (the generator's SITE_NULL), in ps: a
# site arc the directory lacks keeps it.
STUB = 20

# A row buffer's delay tap. nextpnr sets VAL1 on a row buffer it feeds from an
# even CLK_CMT_DRVR_TRI_ESD (fasm.cc, row_buffer_tap), so that pip carries one
# tap step, in ps [fast min, fast max, slow min, slow max]. Measured from
# Vivado's SDF of one design built with its clocks timed (taps set) and
# untimed (all VAL0), on the same routes, on the xcku3p's -2 grade. VAL2 and
# VAL3 are two and three steps. Every grade takes the -2 grade's step.
TAP_STEP = [95, 103, 165, 179]
EVEN_ESD = re.compile(r"CLK_CMT_DRVR_TRI_ESD_\d*[02468]_CLK_OUT_SCHMITT_B")
ROW_BUFFER_IN = re.compile(r"CLK_BUFCE_ROW_FSR_\d+_CLK_IN")


def value(quad):
    """A TimingValue of exactly these four (its constructor takes 0 as unset)."""
    v = TimingValue()
    v.fast_min, v.fast_max, v.slow_min, v.slow_max = quad
    return v


def ps(*ns):
    return [round(v * 1000) for v in ns]


def corners(entry):
    """An SDF delay's fast and slow (X-Ray's rising and falling) as a quad."""
    return ps(entry.rising.minv, entry.rising.maxv, entry.falling.minv, entry.falling.maxv)


def span(check):
    return ps(check.minv, check.maxv, check.minv, check.maxv)


class TimingDir:
    def __init__(self, path, timing):
        self.timing = timing
        self.grades = sorted(entry.name for entry in os.scandir(path) if entry.is_dir())
        self.delays = defaultdict(dict)  # a way into, out of or within a site -> {grade: quad}
        self.cells = defaultdict(dict)  # (cell type, "<site type>/<bel>") -> {grade: SDF entries}
        self.pips = defaultdict(lambda: defaultdict(dict))  # tile type -> (src, dst) -> {grade: quad}
        self.wires = defaultdict(lambda: defaultdict(dict))  # tile type -> wire -> {grade: quad}
        self.in_cap = defaultdict(lambda: defaultdict(dict))  # tile type -> (src, dst) -> {grade: fF}
        self.res = defaultdict(lambda: defaultdict(dict))  # tile type -> wire -> {grade: ohms}
        for g in self.grades:
            for name in os.listdir(os.path.join(path, g)):
                m = re.fullmatch(r"tile_type_(.*)\.json", name)
                if not m:
                    continue
                with open(os.path.join(path, g, name)) as f:
                    tt = json.load(f)
                for pip in tt["pips"].values():
                    key = (pip["src_wire"], pip["dst_wire"])
                    self.pips[m.group(1)][key][g] = ps(*map(float, pip["src_to_dst"]["delay"]))
                    self.in_cap[m.group(1)][key][g] = float(pip["src_to_dst"].get("in_cap", 0))
                for wire, data in tt["wires"].items():
                    self.wires[m.group(1)][wire][g] = ps(*map(float, data["delay"]))
                    self.res[m.group(1)][wire][g] = float(data.get("res", 0))
            timings = os.path.join(path, g, "timings")
            for name in os.listdir(timings):
                for (cell_type, inst), cell in parse_sdf.parse_sdf_file(os.path.join(timings, name)).cells.items():
                    if "/" in inst:
                        self.cells[(cell_type, inst)][g] = cell.entries
                        continue
                    for e in cell.entries:
                        self.delays[f"{'in' if e.kind == 'PORT' else 'out'}:{inst}/{e.pin}"][g] = corners(e)
                    for (src, dst), e in cell.interconnect.items():
                        self.delays[f"inside:{inst}/{src}>{inst}/{dst}"][g] = corners(e)
        timing.set_speed_grades(self.grades)
        self.named = {}  # delays by grade -> pip class name
        self.nodes = set()
        self.missing = defaultdict(set)  # kind -> what the directory lacks, timed as without it

    def timed(self, delays):
        """These delays, where every grade has one."""
        return delays if delays and len(delays) == len(self.grades) else None

    def pip_class(self, delays, in_cap=None):
        """The pip class of these delays and in_caps by grade, made the
        first time."""
        in_cap = in_cap or {}
        key = tuple((tuple(delays[g]), in_cap.get(g, 0)) for g in self.grades)
        if key not in self.named:
            self.named[key] = name = f"t{len(self.named)}"
            for g in self.grades:
                # As X-Ray's: femtofarads the generator scales by 1000.
                self.timing.set_pip_class(g, name, value(delays[g]), in_cap=TimingValue(round(in_cap.get(g, 0) * 1000)))
        return self.named[key]

    def zero(self):
        return self.pip_class({g: [0, 0, 0, 0] for g in self.grades})

    def stub(self, what):
        """The stub site pip's class, for a site arc the directory lacks."""
        self.missing["site arcs"].add(what)
        return self.pip_class({g: [STUB] * 4 for g in self.grades})

    def tile_pip(self, tile_type, src, dst, fallback):
        """A tile pip's class; where no grade times it, the quad `fallback`
        (X-Ray's delays) in every grade."""
        delays = self.timed(self.pips[tile_type].get((src, dst)))
        if delays and EVEN_ESD.fullmatch(src) and ROW_BUFFER_IN.fullmatch(dst):
            delays = {g: [d + s for d, s in zip(q, TAP_STEP)] for g, q in delays.items()}
        if delays:
            return self.pip_class(delays, self.in_cap[tile_type][(src, dst)])
        self.missing["tile pips"].add((tile_type, src, dst))
        return self.pip_class({g: fallback for g in self.grades})

    def node_class(self, wires):
        """The node class of (tile type, wire)s: their delays and res summed."""
        timed = [(tt, w) for tt, w in wires if self.timed(self.wires[tt].get(w))]
        # X-Ray has no wire delay to keep: an untimed wire adds none
        self.missing["wires"].update(w for w in wires if w not in timed)
        if not timed:
            return ""
        total = {g: [sum(self.wires[tt][w][g][i] for tt, w in timed) for i in range(4)] for g in self.grades}
        res = {g: round(sum(self.res[tt][w].get(g, 0) for tt, w in timed)) for g in self.grades}
        name = "n" + "_".join(str(v) for g in self.grades for v in total[g] + [res[g]])
        if name not in self.nodes:
            self.nodes.add(name)
            for g in self.grades:
                # As X-Ray's: ohms the generator takes as they are.
                self.timing.set_node_class(g, name, value(total[g]), res=TimingValue(res[g]))
        return name

    def site(self, sv):
        return Site(self, sv)

    def report(self, file):
        """How much the directory lacked, and so was timed as without it."""
        for kind, what in sorted(self.missing.items()):
            print(f"timing: {len(what)} {kind} not in the timing directory", file=file)
            by_type = defaultdict(int)
            for w in what:
                by_type[w[0]] += 1
            for t, n in sorted(by_type.items(), key=lambda kv: -kv[1])[:5]:
                print(f"    {t:<28} {n:6}", file=file)

    def arcs(self, cell, entries, clocks=lambda pin, clock: clock, clocked=True, renamed={}):
        """Add these SDF entries' arcs on the rising edge to `cell`, each
        once -- clock-to-out arcs only if `clocked`; `clocks` names the clock
        a pin's check or output is by; `renamed` gives the cell's name of a
        bel pin it names otherwise."""
        entries = [rename(e, renamed) for e in entries] if renamed else entries
        seen = set()
        # A pin the checks are clocked by: X-Ray writes its clock-to-out as
        # IOPATH CLK O6, without the edge.
        clock_pins = {e.clock[1] if isinstance(e.clock, list) else e.clock for e in entries if isinstance(e, parse_sdf.SetupHoldCheck)}
        for e in entries:
            if isinstance(e, parse_sdf.IOPath) and (isinstance(e.from_pin, list) or e.from_pin in clock_pins):
                edge, clock = e.from_pin if isinstance(e.from_pin, list) else ("posedge", e.from_pin)
                if clocked and edge == "posedge" and ("out", e.to_pin) not in seen:
                    seen.add(("out", e.to_pin))
                    cell.add_clock_out(clocks(e.to_pin, clock), e.to_pin, EDGES[edge], value(corners(e)))
            elif isinstance(e, parse_sdf.IOPath) and ("comb", e.from_pin, e.to_pin) not in seen:
                seen.add(("comb", e.from_pin, e.to_pin))
                cell.add_comb_arc(e.from_pin, e.to_pin, value(corners(e)))
            elif isinstance(e, parse_sdf.SetupHoldCheck):
                # SETUPHOLD names the edge; X-Ray's SETUP and HOLD, merged, the clock alone
                edge, clock = e.clock if isinstance(e.clock, list) else ("posedge", e.clock)
                if edge == "posedge" and ("check", e.pin) not in seen:
                    seen.add(("check", e.pin))
                    cell.add_setup_hold(clocks(e.pin, clock), e.pin, EDGES[edge], value(span(e.setup)), value(span(e.hold)))

    def comb_variants(self, grade):
        # A packed type can occupy several BELs. Bound delays across them.
        for variant, types in COMB_CELLS.items():
            delays = defaultdict(list)
            for (kind, _), grades in self.cells.items():
                if kind in types:
                    for entry in grades.get(grade, []):
                        if isinstance(entry, parse_sdf.IOPath):
                            delays[entry.from_pin, entry.to_pin].append(corners(entry))
            if delays:
                cell = self.timing.add_cell_variant(grade, variant)
                for (src, dst), values in sorted(delays.items()):
                    lo, hi, slow_lo, slow_hi = zip(*values)
                    cell.add_comb_arc(src, dst, value((min(lo), max(hi), min(slow_lo), max(slow_hi))))

    def iddre1_variants(self, grade):
        # The SDF lists both polarities of both clocks for each pin. Keep
        # two capture checks on D, but only the active launch edge per Q.
        entries = self.cells.get(("IDDRE1", "BITSLICE_COMPONENT_RX_TX/ISERDES"), {}).get(grade)
        if not entries:
            return
        for mode, inv_c, inv_cb in itertools.product(("OPPOSITE", "SAME"), (0, 1), (0, 1)):
            cell = self.timing.add_cell_variant(grade, f"IDDRE1_{mode}_{inv_c}{inv_cb}")
            active = {"CLK": "negedge" if inv_c else "posedge", "CLK_B": "negedge" if inv_cb else "posedge"}
            # Packed Q0/Q1 are primitive Q1/Q2. Both SAME_EDGE modes
            # transfer the second sample to C before presenting it.
            launch = {"Q0": "CLK", "Q1": "CLK_B" if mode == "OPPOSITE" else "CLK"}
            for entry in entries:
                if isinstance(entry, parse_sdf.SetupHoldCheck) and entry.pin == "D":
                    edge, clock = entry.clock
                    if active.get(clock) == edge:
                        cell.add_setup_hold(clock, "D", EDGES[edge], value(span(entry.setup)), value(span(entry.hold)))
                elif isinstance(entry, parse_sdf.IOPath):
                    edge, clock = entry.from_pin
                    if launch.get(entry.to_pin) == clock and active.get(clock) == edge:
                        cell.add_clock_out(clock, entry.to_pin, EDGES[edge], value(corners(entry)))

    def cell_variants(self, fallback={}):
        """Every grade's cell variants; an arc the directory lacks takes
        `fallback`'s for its variant (X-Ray's SDF entries)."""
        for g in self.grades:
            self.comb_variants(g)
            self.iddre1_variants(g)
            for variant, source in CLOCK_BUFFERS.items():
                entries = self.cells.get(source, {}).get(g)
                if not entries:
                    continue
                cell = self.timing.add_cell_variant(g, variant)
                self.arcs(cell, [entry for entry in entries if isinstance(entry, parse_sdf.SetupHoldCheck)])
                if variant == "BUFCE_BUFCE":
                    for entry in entries:
                        if isinstance(entry, parse_sdf.IOPath) and entry.from_pin == ["posedge", "I"]:
                            cell.add_comb_arc("I", "O", value(corners(entry)))
            for variant, (sources, clocked) in CELLS.items():
                cell = self.timing.add_cell_variant(g, variant)
                entries = [e for source in sources for e in self.cells.get(source, {}).get(g, [])]
                self.arcs(cell, entries + fallback.get(variant, []), clocked=clocked, renamed=RENAMED.get(variant, {}))
            for variant, source in BRAMS.items():
                # The output registers' clocks are not the uarch's; a
                # 7-series RAMB36's lower half is checked as its upper is (an
                # UltraScale+ one's SDF states both halves).
                entries = [e for e in self.cells.get(source, {}).get(g, []) if "REGCLK" not in str(e.from_pin if isinstance(e, parse_sdf.IOPath) else e.clock)]
                if variant.startswith("RAMB36E1"):
                    entries += [lower(e) for e in entries if upper(e)]
                for wsdp, rsdp, mode_a, mode_b in itertools.product((False, True), (False, True), WRITE_MODES, WRITE_MODES):
                    cell = self.timing.add_cell_variant(g, f"{variant}_{'WSDP' if wsdp else 'WTDP'}_{'RSDP' if rsdp else 'RTDP'}_{mode_a}_{mode_b}")
                    self.arcs(cell, entries, lambda pin, clock, wsdp=wsdp, rsdp=rsdp: dual_port(pin, clock, wsdp, rsdp))


def rename(e, renamed):
    """An SDF entry with its pins named as `renamed` says."""
    pin = lambda name: [name[0], renamed.get(name[1], name[1])] if isinstance(name, list) else renamed.get(name, name)
    if isinstance(e, parse_sdf.IOPath):
        return parse_sdf.IOPath(pin(e.from_pin), pin(e.to_pin), e.rising, e.falling)
    if isinstance(e, parse_sdf.SetupHoldCheck):
        return parse_sdf.SetupHoldCheck(pin(e.pin), pin(e.clock), e.setup, e.hold)
    return e


def dual_port(pin, clock, wsdp, rsdp):
    """In simple dual port, port A's data is written by port B's clock, and
    port B's is read by port A's."""
    if wsdp and pin.startswith(("DIADI", "DIPADIP", "DINADIN", "DINPADINP")):
        return clock.replace("CLKARDCLK", "CLKBWRCLK")
    if rsdp and pin.startswith(("DOBDO", "DOPBDOP", "DOUTBDOUT", "DOUTPBDOUTP")):
        return clock.replace("CLKBWRCLK", "CLKARDCLK")
    return clock


def upper(e):
    """A RAMB36 check on an upper-half pin (`WEAU0`) whose lower half
    (`WEAL0`) the SDF leaves out."""
    return isinstance(e, parse_sdf.SetupHoldCheck) and re.fullmatch(r"[A-Z]+U\d*", e.pin) and not e.pin.startswith("ADDR")


def lower(e):
    return parse_sdf.SetupHoldCheck(re.sub(r"U(\d*)$", r"L\1", e.pin), e.clock, e.setup, e.hold)


class Site:
    """The delays of one site variant's pips. A bel pin's way in (`in:`) is
    on the pip into the site wire it is on, and its way out (`out:`) on the
    pip out of it; the way from a site pin is the pin's entrance's delay and
    the pip after it the rest. Where one site wire carries several bel pins'
    ways, it takes the least of them (a LUT's input is its 6-LUT's, a
    clock the flip-flops')."""

    def __init__(self, timing, sv):
        self.t = timing
        self.st = sv.site_type()
        self.ins = defaultdict(list)  # site wire -> bel input pins on it
        self.outs = defaultdict(list)
        for bel in sv.bels():
            if bel.bel_class() != "BEL":
                continue
            for pin in bel.pins():
                # A BIDIR pin is a way both in and out (as the generator's site pins are)
                name = f"{self.st}/{bel.name()}/{pin.name}"
                if pin.dir() in ("OUTPUT", "BIDIR"):
                    self.outs[pin.site_wire().name()].append(name)
                if pin.dir() != "OUTPUT":
                    self.ins[pin.site_wire().name()].append(name)

    def least(self, names):
        """The delays of the least (slow max) of these terms in each grade, or None."""
        known = [d for d in (self.t.timed(self.t.delays.get(n)) for n in names) if d]
        if not known:
            return None
        return {g: min((d[g] for d in known), key=lambda quad: quad[3]) for g in self.t.grades}

    def way_in(self, wire):
        return self.least(f"in:{p}" for p in self.ins[wire])

    def way_out(self, wire):
        return self.least(f"out:{p}" for p in self.outs[wire])

    def named(self, delays, arc=None):
        """These delays' class. Where they are missing for `arc`, a way to or
        from bel pins, the stub's; with no bel pins on the way, none."""
        if delays:
            return self.t.pip_class(delays)
        if arc:
            return self.t.stub((self.st, arc))
        return self.t.zero()

    def entrance(self, wire):
        return self.named(self.way_in(wire), f"into {wire}" if self.ins[wire] else None)

    def exit(self, wire):
        return self.named(self.way_out(wire), f"out of {wire}" if self.outs[wire] else None)

    def internal(self, src, dst):
        if self.outs[src] and self.ins[dst]:
            return self.named(self.least(f"inside:{d}>{s}" for d in self.outs[src] for s in self.ins[dst]), f"{src} to {dst}")
        if self.ins[dst]:
            # The rest of the way from a site pin: its entrance has the
            # way into the bel pins on its own wire.
            into, before = self.way_in(dst), self.way_in(src)
            if into and before:
                into = {g: [max(0, a - b) for a, b in zip(into[g], before[g])] for g in self.t.grades}
            return self.named(into, f"into {dst}")
        return self.exit(src)

    def route_through(self, lut, i):
        """LUT `lut`'s input `i` (`A`, 3) to its 6-LUT's output, out of the
        site: in, through, out."""
        parts = [self.way_in(f"{lut}{i}"), self.least([f"out:{self.st}/{lut}6LUT/O6"])]
        arcs = {}
        for g, entries in self.t.cells.get(("LUT6", f"{self.st}/{lut}6LUT"), {}).items():
            for e in entries:
                if isinstance(e, parse_sdf.IOPath) and e.from_pin == f"A{i}" and e.to_pin == "O6":
                    arcs[g] = corners(e)
        if None in parts or not self.t.timed(arcs):
            return self.t.stub((self.st, f"{lut}{i} through {lut}6LUT"))
        return self.t.pip_class({g: [parts[0][g][k] + parts[1][g][k] + arcs[g][k] for k in range(4)] for g in self.t.grades})
