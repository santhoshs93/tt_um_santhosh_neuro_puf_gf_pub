# SPDX-FileCopyrightText: (c) 2026 Prof. Santhosh Sivasubramani, IIT Delhi
# SPDX-License-Identifier: Apache-2.0
"""Cocotb testbench for tt_um_santhosh_neuro_puf_gf.

Validates the LFSR-arbiter PUF: 8 distinct-tap LFSRs drive a 6-bit
challenge -> 1 response bit arbiter over a programmable 2^N cycle
window, 64 challenges build a 64-bit response, optional XOR with a
host-loaded memristor vector. All tests are deterministic because the
LFSRs reset to fixed seeds.
"""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


# --- SPI helpers (shared frame: R/Wn + 7-bit addr + 8-bit data, mode-0) ---
MOSI_BIT = 1
SCK_BIT = 3


async def reset_dut(dut):
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0b00001       # spi_cs_n = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


async def spi_write(dut, addr, data):
    word = ((addr & 0x7F) << 8) | (data & 0xFF)
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 4)
    for i in range(16):
        b = (word >> (15 - i)) & 1
        dut.uio_in.value = b << MOSI_BIT
        await ClockCycles(dut.clk, 4)
        dut.uio_in.value = (b << MOSI_BIT) | (1 << SCK_BIT)
        await ClockCycles(dut.clk, 4)
        dut.uio_in.value = b << MOSI_BIT
        await ClockCycles(dut.clk, 2)
    dut.uio_in.value = 1
    await ClockCycles(dut.clk, 4)


async def spi_read(dut, addr):
    word = (1 << 15) | ((addr & 0x7F) << 8)
    dut.uio_in.value = 0
    await ClockCycles(dut.clk, 4)
    data = 0
    for i in range(16):
        b = (word >> (15 - i)) & 1
        dut.uio_in.value = b << MOSI_BIT
        await ClockCycles(dut.clk, 4)
        dut.uio_in.value = (b << MOSI_BIT) | (1 << SCK_BIT)
        await ClockCycles(dut.clk, 2)
        if i >= 8:
            miso = (int(dut.uio_out.value) >> 2) & 1
            data = ((data << 1) | miso) & 0xFF
        await ClockCycles(dut.clk, 2)
        dut.uio_in.value = b << MOSI_BIT
        await ClockCycles(dut.clk, 2)
    dut.uio_in.value = 1
    await ClockCycles(dut.clk, 4)
    return data


async def start_clock(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())


# --- Register addresses ---
R_CTRL = 0x00
R_CHAL = 0x01
R_CYCLES = 0x02
R_CHAL_MAX = 0x03
R_RESP0 = 0x04
R_RESP7 = 0x0B
R_MVEC0 = 0x0C
R_MVEC7 = 0x13
R_STATUS = 0x1E
R_CHAL_IDX = 0x1F
R_W1C = 0x20


def ctrl_val(global_en=0, start=0, mem_xor_en=0, clear_resp=0, irq_en=0):
    return (
        (global_en & 1)
        | ((start & 1) << 1)
        | ((mem_xor_en & 1) << 3)
        | ((clear_resp & 1) << 4)
        | ((irq_en & 1) << 7)
    )


def cycles_val(exp_n, run_sweep=0):
    # Register 0x02: [4]=run_sweep, [3:0]=window exponent
    return ((exp_n & 0x0F) | ((run_sweep & 1) << 4))


async def run_to_done(dut, timeout_cycles=200_000):
    for _ in range(timeout_cycles // 100):
        await ClockCycles(dut.clk, 100)
        if (int(dut.uio_out.value) >> 5) & 1:
            return
    assert False, "timeout waiting for done"


async def read_response(dut):
    lo = []
    for i in range(8):
        lo.append(await spi_read(dut, R_RESP0 + i))
    return sum(v << (8 * i) for i, v in enumerate(lo))


# --- Python model: replicate the 8 LFSRs bit-for-bit ---
class Puf:
    def __init__(self):
        # seeds match project.v
        self.s = [0x001, 0x002, 0x004, 0x008,
                  0x010, 0x020, 0x040, 0x080]

    def _step(self, idx, val):
        # taps:
        #   0: [9,6]         1: [9,5]         2: [9,4]         3: [9,2]
        #   4: [9,7,6,5]     5: [9,8,7,4]     6: [9,8,6,3]     7: [9,8,5,2]
        if   idx == 0: fb = ((val >> 9) ^ (val >> 6)) & 1
        elif idx == 1: fb = ((val >> 9) ^ (val >> 5)) & 1
        elif idx == 2: fb = ((val >> 9) ^ (val >> 4)) & 1
        elif idx == 3: fb = ((val >> 9) ^ (val >> 2)) & 1
        elif idx == 4: fb = ((val >> 9) ^ (val >> 7) ^ (val >> 6) ^ (val >> 5)) & 1
        elif idx == 5: fb = ((val >> 9) ^ (val >> 8) ^ (val >> 7) ^ (val >> 4)) & 1
        elif idx == 6: fb = ((val >> 9) ^ (val >> 8) ^ (val >> 6) ^ (val >> 3)) & 1
        else:          fb = ((val >> 9) ^ (val >> 8) ^ (val >> 5) ^ (val >> 2)) & 1
        return (((val << 1) | fb) & 0x3FF)

    def step(self):
        self.s = [self._step(i, v) for i, v in enumerate(self.s)]

    def bits(self):
        # Output "bit" == LSB of current state (matches Verilog lfsrN[0])
        return [v & 1 for v in self.s]

    def arbiter_bit(self, challenge, window):
        idx_a = (challenge >> 3) & 7
        idx_b = challenge & 7
        # Match RTL exactly: the LFSR steps each cycle of the EVAL window,
        # and on each step we count the current lfsrN[0] BEFORE the step
        # (because the RTL samples lfsr_bits in the same cycle it increments
        # cnt, and the LFSR shift is also non-blocking). Concretely: on
        # entry to S_EVAL the FSM has already seen one lfsr_en cycle (the
        # S_IDLE->S_EVAL transition also set lfsr_en), but the EVAL body
        # reads lfsr_bits combinationally from the CURRENT state and then
        # both cnt and lfsr advance together. So for cycle k in 0..window-1
        # we sample the state that has been stepped k+1 times since reset-
        # release of the arbiter (because state S_IDLE -> S_EVAL also ran a
        # cycle of lfsr_en=1 between them).
        # --> Advance once for the S_IDLE->S_EVAL edge, then "window" times
        #     for the EVAL body.
        cnt_a = 0
        cnt_b = 0
        for _ in range(window):
            b = self.bits()
            cnt_a += b[idx_a]
            cnt_b += b[idx_b]
            self.step()
        return cnt_a, cnt_b


def golden_sweep(challenges, window):
    """Reproduce the RTL response-bit sequence. RTL behaviour:
       S_IDLE -> S_EVAL edge: lfsr_en transitions 0->1, but LFSR does not
         step during that edge (lfsr_en is non-blocking; the flop sees
         lfsr_en=1 starting NEXT cycle).
       S_EVAL: each cycle samples current LSB, counts, LFSR steps at end.
       S_LATCH + S_NEXT: lfsr_en=1 both cycles, LFSR steps twice between
         windows.
    """
    puf = Puf()
    bits = []
    for i, c in enumerate(challenges):
        a, b = puf.arbiter_bit(c, window)
        # LATCH + NEXT = 2 extra cycles with lfsr_en=1
        puf.step()
        puf.step()
        bits.append(1 if a > b else 0)
    return bits


# ---------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------
@cocotb.test()
async def t01_reset_defaults(dut):
    await start_clock(dut)
    await reset_dut(dut)
    assert await spi_read(dut, R_CTRL) == 0x00
    assert await spi_read(dut, R_CHAL) == 0x00
    # default cycles reg = 0x08 (window 2^8, run_sweep=0)
    assert await spi_read(dut, R_CYCLES) == 0x08
    # default chal_max = 64
    assert await spi_read(dut, R_CHAL_MAX) == 64
    status = await spi_read(dut, R_STATUS)
    assert (status >> 7) & 1 == 0  # busy=0
    assert (status >> 6) & 1 == 0  # done=0


@cocotb.test()
async def t02_mem_vec_rw(dut):
    await start_clock(dut)
    await reset_dut(dut)
    for i, v in enumerate([0xA5, 0x5A, 0xFF, 0x00, 0xDE, 0xAD, 0xBE, 0xEF]):
        await spi_write(dut, R_MVEC0 + i, v)
    for i, v in enumerate([0xA5, 0x5A, 0xFF, 0x00, 0xDE, 0xAD, 0xBE, 0xEF]):
        assert await spi_read(dut, R_MVEC0 + i) == v, f"mvec[{i}]={v:#04x}"


@cocotb.test()
async def t03_resp_host_write(dut):
    """Host can preload resp[] bytes when !busy (used for test scaffolding
    and for IDs). Also checks clear_resp zeroes them."""
    await start_clock(dut)
    await reset_dut(dut)
    pattern = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88]
    for i, v in enumerate(pattern):
        await spi_write(dut, R_RESP0 + i, v)
    for i, v in enumerate(pattern):
        assert await spi_read(dut, R_RESP0 + i) == v
    # clear
    await spi_write(dut, R_CTRL, ctrl_val(clear_resp=1))
    await ClockCycles(dut.clk, 5)
    for i in range(8):
        assert await spi_read(dut, R_RESP0 + i) == 0


@cocotb.test()
async def t04_single_challenge_run(dut):
    """Run a single challenge (run_sweep=0) at challenge=0x09 (idx_a=1,
    idx_b=1 is degenerate; use 0x12 -> idx_a=2, idx_b=2, still degenerate;
    use 0x08 -> idx_a=1, idx_b=0). Window exp = 4 (16 cycles)."""
    await start_clock(dut)
    await reset_dut(dut)
    chal = 0x08
    window_exp = 4
    await spi_write(dut, R_CHAL,    chal)
    await spi_write(dut, R_CYCLES,  cycles_val(window_exp, run_sweep=0))
    # expected: golden model reproduces this exactly
    expected_bit = golden_sweep([chal], 1 << window_exp)[0]
    # start
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    b0 = await spi_read(dut, R_RESP0)
    # Single-challenge mode writes to resp_byte[chal>>3][chal&7]. chal=0x08
    # -> byte 1, bit 0.
    got = (await spi_read(dut, R_RESP0 + 1)) & 1
    assert got == expected_bit, f"chal=0x08 resp={got} expected {expected_bit}"
    # Status sticky done
    st = await spi_read(dut, R_STATUS)
    assert (st >> 6) & 1 == 1


@cocotb.test()
async def t05_sweep_64_matches_golden(dut):
    """Full 64-challenge sweep with window exp = 4 (16 cycles)."""
    await start_clock(dut)
    await reset_dut(dut)
    window_exp = 4
    await spi_write(dut, R_CYCLES, cycles_val(window_exp, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 64)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    got = await read_response(dut)
    expected = sum(
        b << i for i, b in enumerate(golden_sweep(list(range(64)), 1 << window_exp))
    )
    assert got == expected, f"sweep64 got={got:016x} exp={expected:016x}"


@cocotb.test()
async def t06_window_exp_clamp_low(dut):
    """Write cyc_exp=2 (below 4) -> clamped to 4 -> readback of the raw
    register is 2 but effective window is 16 cycles. Response should match
    window=16."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(2, run_sweep=0))  # raw 2
    chal = 0x08
    await spi_write(dut, R_CHAL, chal)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut, timeout_cycles=50_000)
    got = (await spi_read(dut, R_RESP0 + 1)) & 1
    expected = golden_sweep([chal], 1 << 4)[0]
    assert got == expected


@cocotb.test()
async def t07_window_exp_clamp_high(dut):
    """Write cyc_exp=15 -> clamped to 12 -> 4096 cycles. Use just 2
    challenges in sweep so sim time is bounded."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES,  cycles_val(15, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 2)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut, timeout_cycles=200_000)
    got0 = (await spi_read(dut, R_RESP0)) & 0x03   # 2 bits
    expected_bits = golden_sweep([0, 1], 1 << 12)
    expected = expected_bits[0] | (expected_bits[1] << 1)
    assert got0 == expected


@cocotb.test()
async def t08_start_bit_self_clears(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    ctrl = await spi_read(dut, R_CTRL)
    assert (ctrl >> 1) & 1 == 0, "start bit did not self-clear"
    assert ctrl & 1 == 1, "global_en cleared by mistake"


@cocotb.test()
async def t09_done_w1c_clear(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    assert (await spi_read(dut, R_STATUS) >> 6) & 1 == 1
    await spi_write(dut, R_W1C, 1 << 6)
    await ClockCycles(dut.clk, 5)
    assert (await spi_read(dut, R_STATUS) >> 6) & 1 == 0


@cocotb.test()
async def t10_irq_sticky(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1, irq_en=1))
    await run_to_done(dut)
    st = await spi_read(dut, R_STATUS)
    assert (st >> 5) & 1 == 1, f"irq sticky bit not set: status={st:#04x}"
    # uio[6] = irq
    assert (int(dut.uio_out.value) >> 6) & 1 == 1
    # W1C clear
    await spi_write(dut, R_W1C, 1 << 5)
    await ClockCycles(dut.clk, 5)
    assert (await spi_read(dut, R_STATUS) >> 5) & 1 == 0


@cocotb.test()
async def t11_irq_disabled(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1, irq_en=0))
    await run_to_done(dut)
    # done still sticky but irq not asserted
    assert (await spi_read(dut, R_STATUS) >> 6) & 1 == 1
    assert (await spi_read(dut, R_STATUS) >> 5) & 1 == 0
    assert (int(dut.uio_out.value) >> 6) & 1 == 0


@cocotb.test()
async def t12_busy_during_eval(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(8, run_sweep=0))  # 256 cycles
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    # 20 cycles in: busy must be high
    await ClockCycles(dut.clk, 20)
    assert (int(dut.uio_out.value) >> 4) & 1 == 1, "busy not high mid-eval"
    # and the status MSB
    assert (await spi_read(dut, R_STATUS) >> 7) & 1 == 1
    await run_to_done(dut)
    # after done: busy clear
    assert (int(dut.uio_out.value) >> 4) & 1 == 0


@cocotb.test()
async def t13_no_run_when_global_en_low(dut):
    """start_req with global_en=0 must NOT start the FSM."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=0, start=1))
    await ClockCycles(dut.clk, 200)
    assert (int(dut.uio_out.value) >> 4) & 1 == 0, "busy should stay low"
    assert (await spi_read(dut, R_STATUS) >> 6) & 1 == 0, "done should stay 0"
    # start bit stays set (not consumed)
    ctrl = await spi_read(dut, R_CTRL)
    assert (ctrl >> 1) & 1 == 1


@cocotb.test()
async def t14_chal_max_limits_sweep(dut):
    """Program chal_max=4 -> sweep should stop after 4 challenges. The
    final chal_idx register reads 3 (0..3 inclusive)."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES,    cycles_val(4, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX,  4)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    idx = await spi_read(dut, R_CHAL_IDX)
    assert (idx & 0x3F) == 3, f"final chal_idx={idx & 0x3F}"
    expected = golden_sweep(list(range(4)), 1 << 4)
    got0 = await spi_read(dut, R_RESP0)
    got_bits = [(got0 >> i) & 1 for i in range(4)]
    assert got_bits == expected, f"got {got_bits} exp {expected}"


@cocotb.test()
async def t15_degenerate_challenge_uses_mem_vec(dut):
    """When idx_a == idx_b (e.g. chal=0x00 -> a=b=0), the RTL substitutes
    the mem_vec bit for that position. Preload mem_vec[0]=0x01 and
    challenge=0 -> expect resp[0][0] = 1."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_MVEC0, 0x01)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x00)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    assert (await spi_read(dut, R_RESP0)) & 1 == 1


@cocotb.test()
async def t16_mem_xor_en_flips_bits(dut):
    """With mem_xor_en=1 and mem_vec all-ones, every response bit flips
    relative to the mem_xor_en=0 run — EXCEPT degenerate ones (idx_a==idx_b)
    where resp_bit_pre already equals mem_vec bit, so XOR yields 0.
    Challenges with idx_a==idx_b are 0x00,0x09,0x12,0x1B,0x24,0x2D,0x36,0x3F
    (8 of the 64)."""
    await start_clock(dut)
    await reset_dut(dut)
    window_exp = 4
    # --- Run 1: mem_xor_en=0 ---
    await spi_write(dut, R_CYCLES, cycles_val(window_exp, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 64)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1, mem_xor_en=0))
    await run_to_done(dut)
    r0 = await read_response(dut)
    # clear done, preload mem_vec all 0xFF
    await spi_write(dut, R_W1C, 1 << 6)
    for i in range(8):
        await spi_write(dut, R_MVEC0 + i, 0xFF)
    await spi_write(dut, R_CTRL, ctrl_val(clear_resp=1))
    await ClockCycles(dut.clk, 5)
    # --- Run 2: mem_xor_en=1, mem_vec=all-ones ---
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1, mem_xor_en=1))
    await run_to_done(dut)
    r1 = await read_response(dut)
    # Non-degenerate bits should flip; degenerate bits should be 0 in r1
    # (pre-XOR is the mem_vec bit = 1; XOR with 1 -> 0).
    degenerate_chals = [0x00, 0x09, 0x12, 0x1B, 0x24, 0x2D, 0x36, 0x3F]
    degen_mask = 0
    for c in degenerate_chals:
        byte_idx = c >> 3
        bit_idx = c & 7
        degen_mask |= 1 << (8 * byte_idx + bit_idx)
    # For non-degenerate positions: r1 = ~r0 (within those bits).
    non_degen = ((1 << 64) - 1) ^ degen_mask
    assert (r1 & non_degen) == ((~r0) & non_degen & ((1 << 64) - 1)), \
        f"xor-flip mismatch: r0={r0:016x} r1={r1:016x} mask={non_degen:016x}"
    # For degenerate positions: r1 bits must be 0 (pre=mem_vec=1, XOR 1 = 0)
    assert (r1 & degen_mask) == 0, f"degen bits not zero: {r1 & degen_mask:016x}"


@cocotb.test()
async def t17_uo_out_mirrors_resp0(dut):
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_RESP0, 0xA5)
    await ClockCycles(dut.clk, 5)
    assert int(dut.uo_out.value) == 0xA5


@cocotb.test()
async def t18_reset_clears_resp(dut):
    """A write to resp[], then reset, must zero resp[]."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_RESP0, 0x5A)
    assert await spi_read(dut, R_RESP0) == 0x5A
    # assert reset
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert await spi_read(dut, R_RESP0) == 0x00


@cocotb.test()
async def t19_sweep_small_repeatable(dut):
    """Running the same sweep twice from reset yields identical result."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 8)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    r0 = await spi_read(dut, R_RESP0)
    # reset + re-run
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 8)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    r1 = await spi_read(dut, R_RESP0)
    assert r0 == r1, f"repeat mismatch: {r0:02x} vs {r1:02x}"


@cocotb.test()
async def t20_chal_idx_progresses(dut):
    """During a sweep run the R_CHAL_IDX register increments.
    Program a long window + few challenges so we can observe mid-sweep."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES,    cycles_val(6, run_sweep=1))  # 64 cyc / chal
    await spi_write(dut, R_CHAL_MAX,  8)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    # wait a bit and sample idx
    samples = []
    for _ in range(8):
        await ClockCycles(dut.clk, 100)
        samples.append((await spi_read(dut, R_CHAL_IDX)) & 0x3F)
    # idx should be monotonically non-decreasing
    for a, b in zip(samples, samples[1:]):
        assert b >= a, f"chal_idx went backwards: {samples}"
    # and reaches 7 by the time we finish
    await run_to_done(dut)
    final = (await spi_read(dut, R_CHAL_IDX)) & 0x3F
    assert final == 7


@cocotb.test()
async def t21_single_chal_clear_and_rerun(dut):
    """After a single-challenge run, clear_resp then re-run and check
    that the response bit lands at the same position with same value."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    b_first = (await spi_read(dut, R_RESP0 + 1)) & 1
    # clear + re-run from reset to get deterministic LFSR state
    await spi_write(dut, R_W1C, 1 << 6)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=0))
    await spi_write(dut, R_CHAL, 0x08)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    b_second = (await spi_read(dut, R_RESP0 + 1)) & 1
    assert b_first == b_second


@cocotb.test()
async def t22_response_is_nontrivial(dut):
    """The 64-bit response must have a balanced popcount for a real PUF —
    NOT all-0 and NOT all-1. We accept any value in [16, 48]."""
    await start_clock(dut)
    await reset_dut(dut)
    await spi_write(dut, R_CYCLES, cycles_val(4, run_sweep=1))
    await spi_write(dut, R_CHAL_MAX, 64)
    await spi_write(dut, R_CTRL, ctrl_val(global_en=1, start=1))
    await run_to_done(dut)
    r = await read_response(dut)
    pc = bin(r).count("1")
    assert 16 <= pc <= 48, f"response popcount {pc} out of 16..48 (r={r:016x})"
