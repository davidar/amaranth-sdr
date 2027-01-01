"""amaranth_dsp: streaming DSP blocks for Amaranth HDL, built around a 60 MS/s complex sample stream.

Modules (import them directly; nothing is imported here, so `import amaranth_dsp` stays cheap):

    ddc        Ddc: per-channel down-converter (exact oscillator, CIC, serial symmetric FIR) + design_taps
    tunable_ddc  TunableDdc: down-converter tuned at run time (32-bit NCO, CIC /R/2 with R from 16 ratios, 47-tap
               compensating FIR /2) + nearest_ratio, inc_for, bit-exact model
    premix     Premix: fixed complex frequency shift (the first stages of Ddc)
    pfb        Pfb: 2x oversampled polyphase filter bank + design_prototype, bin_for_offset, numpy models
    fft        Fft: streaming prime-factor / mixed-radix FFT, one sample per clock, + bit-exact fft_golden
    channelbank  ChannelBank: Pfb + Fft + scale + per-bin strobes on one shared bus (one receiver per bin) +
               bins_for, bit-exact channelbank_model
    bandpower  BankPower, BandMon: per-bin power accumulators and an ADC rail counter, reported as tagged words
    gfsk       GfskMod: 2-FSK / GFSK modulator, bits in, constant-envelope I/Q out (run-time rate and deviation as
               options) + gauss_pulse, inc_rom, cos_table, bit-exact gfsk_model, gfsk_float
    gfsk_rx    GfskRx: GFSK receiver for any carrier in the band, framing set by inputs = TunableDdc + GfskSync (demodulator,
               sync word of 32 or 16 bits) + GfskFramer; gfsk_front (what BleRx is built on), frame_model, whitening
    slotcount  SlotCounters: per-slot event counters (one LUT RAM word per slot, a one-slot-per-clock scanner),
               vector or tagged events, read through the scanner's write-back stream
    logenc     log_encode: 8-bit log code, 8 codes per octave of power (gateware and numpy)
    ppstime    PpsTime: UTC seconds + ticks per sample from a GPS PPS (arm, measured period, flywheel), StampAnchor;
               PpsModel event model, label_from
    splice     Combiner, RailGuard, SplicePre, FrameMeta: two receive chains at different gains joined into one stream
               (the low-gain chain times a tracked ratio wherever the high-gain one clips); clock-level models
    synth_pfb  script: Yosys resource count of Premix + both Pfbs (python -m amaranth_dsp.synth_pfb OUTDIR)
"""
__version__ = "0.1.0"
