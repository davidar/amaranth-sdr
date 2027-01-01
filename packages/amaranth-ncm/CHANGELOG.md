# Changelog

## 0.1.0 (unreleased)

First release.

- `parser`: `NcmOutParser`, host -> device NTBs to a stream of Ethernet frames, NTBs up to a build-time maximum;
  the acceptance rules are in docs/PARSER_RULES.md.
- `wrap`: `NtbWrap`, one frame in, one single-datagram NTB out.
- `mux`: `NtbMux`, several sources of NTBs onto one endpoint with one wSequence, strict priority, start gates.
- `model`: a host's NTB-16 receive path, USB transfer rules, NTBs as Linux lays them out, reference builder and parser.
