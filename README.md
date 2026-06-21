# tt_um_santhosh_neuro_puf_gf

TTGF26a Scenario B tile 7 — a digital Physical Unclonable Function built from
eight distinct-tap maximal-length 10-bit LFSRs acting as synthesizable virtual
ring-oscillators, with an arbiter FSM that compares popcount outputs over a
programmable 2^N-cycle window to produce one response bit per 6-bit challenge.
A 64-challenge sweep yields a 64-bit response that can be XORed with a
host-loaded "memristor vector" for dual-entropy mode.

- PDK: `gf180mcuD`
- Stdcell: `gf180mcu_fd_sc_mcu7t5v0`
- Clock: 25 MHz (signoff corner `nom_tt_025C_3v30`)
- Tile: 1×2 (upsized from 1×1: global-placement utilization 103.6% on 1×1)

See [`docs/info.md`](docs/info.md) for the architecture, register map and
challenge-response protocol. See [`COUNTERFACTUAL.md`](COUNTERFACTUAL.md)
(published after the first green CI run) for real post-PnR metrics.
# Tile 7 — Neuromorphic PUF (ring-oscillator × memristor-seeded LFSR)

- **Repo (future)**: `tt_um_santhosh_neuro_puf_gf` (private)
- **Tile size**: 1x1
- **Target gates**: ~1,200 (~40 % util on GF 1x1)
- **PDK**: `gf180mcuD`
- **Novelty**: ★★★★★ (NEW — requires Patent 7)

## What it is

A **Physically Unclonable Function** that derives a 64-bit device-unique signature
by racing pairs of ring oscillators (on-chip process variability) and mixing the
results with an external memristor-read vector supplied through ui/uio pins
(cross-coupled with Tile 3 / Tile 6 if co-present on the die).

- 8 ring oscillators, paired (C(8,2)=28 pair challenges)
- 6-bit challenge selects the RO pair; output bit = which RO reached 2^N cycles first
- 64-bit response accumulated over 64 challenges (challenge stream programmable)
- Optional XOR with 64-bit memristor vector for dual-entropy mode

## Registers

- 0x00 `reg_ctrl`         — {mem_xor_en, start, global_en}
- 0x01 `reg_challenge`    — 6-bit current challenge
- 0x02 `reg_response_0`  (16 bits)
- 0x03 `reg_response_1`
- 0x04 `reg_response_2`
- 0x05 `reg_response_3`
- 0x06 `reg_mem_vec_lo`   — memristor vector low
- 0x07 `reg_mem_vec_hi`   — memristor vector high
- 0x08 `reg_cycles`       — N in 2^N count threshold
- 0x09 `reg_status`       — {busy, done, challenge_index}

## Pinout

- ui[7:0] = memristor-read byte stream (per challenge)
- uo[7:0] = response byte streamed out, MSB first
- uio[3:0] = SPI
- uio[7:4] = challenge parallel / done / busy

## Why novel

RO-PUFs are well-known; memristor-PUFs too, but the *hybrid* PUF that XORs ring-oscillator
responses with external-memristor reads is a new combination — especially on TinyTapeout
scale (Che 2024, Mathew 2025 — all FPGA prototypes, no open ASIC).

## Status

Folder scaffolded. RTL: to author.
