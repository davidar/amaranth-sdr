# SPDX-License-Identifier: MIT
"""Simulation harness for LoraRx: feed a whole capture, collect what the receiver reports."""

from amaranth.sim import Simulator

from amaranth_lora.gateware.lorarx import LoraRx

META = ("hdr_ok", "hdr_len", "hdr_cr_field", "hdr_crc", "u", "d", "e", "cfo", "shift", "sync0", "sync1", "n_pre",
        "sfd_pos", "payload_pos", "n_sym")


def run_rx(xi, xq, sf, ldro=False, implicit=None, li_reduced=True, sf_min=7, sf_max=12, gap=0, tail_clocks=None):
    """Returns a list of frames: dicts with the META fields, ids, pks, bytes, crc_ok, has_crc, cw_errors (the last
    four only for frames whose header passed and whose payload was fully received)."""
    dut = LoraRx(sf_min=sf_min, sf_max=sf_max)
    sim = Simulator(dut)
    sim.add_clock(1e-8)
    frames = []
    cur = {"ids": [], "pks": []}
    N = 1 << sf
    if tail_clocks is None:
        tail_clocks = 80 * N

    async def drive(ctx):
        ctx.set(dut.sf, sf)
        ctx.set(dut.ldro, ldro)
        ctx.set(dut.li_reduced, li_reduced)
        if implicit is not None:
            ctx.set(dut.implicit, 1)
            ctx.set(dut.impl_len, implicit[0]); ctx.set(dut.impl_cr, implicit[1]); ctx.set(dut.impl_crc, implicit[2])
        n = 0
        while n < len(xi):
            ctx.set(dut.i_in, int(xi[n])); ctx.set(dut.q_in, int(xq[n])); ctx.set(dut.valid, 1)
            _, _, rdy = await ctx.tick().sample(dut.ready)
            if rdy:
                n += 1
                if gap:
                    ctx.set(dut.valid, 0)
                    await ctx.tick().repeat(gap)
        ctx.set(dut.valid, 0)
        await ctx.tick().repeat(tail_clocks)

    async def watch(ctx):
        nonlocal cur
        sigs = [dut.sym_stb, dut.sym_id, dut.sym_pk, dut.frame_stb, dut.stb, dut.data, dut.eof, dut.crc_ok,
                dut.has_crc, dut.cw_errors] + [getattr(dut, k) for k in META]
        async for _c, _r, *v in ctx.tick().sample(*sigs):
            sym_stb, sym_id, sym_pk, frame_stb, stb, data, eof, crc_ok, has_crc, cwe = v[:10]
            meta = dict(zip(META, v[10:]))
            if sym_stb:
                cur["ids"].append(sym_id)
                cur["pks"].append(sym_pk)
            if frame_stb:
                cur.update(meta)
                cur["bytes"] = b""
                if not meta["hdr_ok"]:
                    frames.append(cur)
                    cur = {"ids": [], "pks": []}
            if stb:
                cur["bytes"] += bytes([data])
            if eof:
                cur.update(crc_ok=crc_ok, has_crc=has_crc, cw_errors=cwe)
                frames.append(cur)
                cur = {"ids": [], "pks": []}

    sim.add_testbench(drive)
    sim.add_testbench(watch, background=True)
    sim.run()
    return frames


def compare(model_frames, rtl_frames, sf):
    """Every model frame equal to the RTL's, field for field. The RTL may lack a frame the model cut at the end
    of the capture (the model stops there, the hardware would wait)."""
    assert len(rtl_frames) == len(model_frames), (len(rtl_frames), len(model_frames))
    for f, g in zip(model_frames, rtl_frames):
        assert g["hdr_ok"] == f.hdr_ok
        assert g["payload_pos"] == f.payload_pos % (1 << 32)
        assert g["sfd_pos"] == f.sfd_pos % (1 << 32)
        for k in ("u", "d", "e", "cfo", "shift"):
            assert g[k] == getattr(f, k), k
        assert (g["sync0"], g["sync1"]) == f.sync
        assert g["n_pre"] == f.n_pre
        assert g["ids"] == [int(k) for k in f.ids]
        assert g["pks"] == [int(p) for p in f.pks]
        if f.hdr_ok:
            assert g["n_sym"] == f.n_sym
            d = f.decoded
            assert g["bytes"] == d.payload
            assert g["crc_ok"] == (d.ok if d.crc_ok is not None else 1)
            assert g["cw_errors"] == d.codeword_errors
