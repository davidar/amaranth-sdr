# Test vectors

Each `.json` is one frame as an independent encoder sent it: the payload bytes given to gr-lora_sdr's transmitter
and the chirp id of every payload symbol it produced (header block first), with the modulation (`sf`, `bw_hz`,
`ldro`), the preamble length, the sync word and the header fields.

| file | modulation | frame |
|---|---|---|
| grlora-sf7-bw62k5-cr47-111b | SF7, 62.5 kHz | 111 B, CR 4/7, CRC, 239 symbols |
| grlora-sf7-bw62k5-cr48-16b | SF7, 62.5 kHz | 16 B, CR 4/8, CRC |
| grlora-sf7-bw125-cr46-nocrc-5b | SF7, 125 kHz | 5 B, CR 4/6, no CRC |
| grlora-sf9-bw125-cr45-33b | SF9, 125 kHz | 33 B, CR 4/5, CRC |
| grlora-sf12-bw125-cr48-ldro-9b | SF12, 125 kHz, low data rate optimisation | 9 B, CR 4/8, CRC |

gr-lora_sdr was run as a black box. The chirp ids were read off its noise-free output by dechirping each symbol;
the payloads are random bytes. No waveform is stored: the tests rebuild each frame from the ids with this package's
modulator and pass it through the channel the sidecar names (`channel`: samples per chip, carrier offset, noise,
seed). So what is independent here is the bit chain, which the tests check both ways, symbol for symbol including
the padding. The comparison of the two modulators is in docs/INTEROP.md, not in the tests.

No recording of a real radio is in this package. The code was developed against the author's RTL-SDR recordings of
a commercial LR1110 radio (docs/NOTES.md gives the results), and those recordings are the only on-air evidence for
long interleaving, which no third-party tool implements. They are not published because every frame carries its
sender's identity. Here long interleaving is covered by the specification's worked example and by round trips
through this package's own encoder. `LORA_VECTORS` points the vector tests at another directory of the same format.
