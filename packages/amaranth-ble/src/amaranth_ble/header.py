"""The header rules of guard.py as plain Python, without Amaranth: tables and reference functions.

For host software that predicts what a guarded receiver does with a PDU (test frames, receiver models, simulators)
without importing Amaranth. guard.py builds the gateware from the same tables; the rules and their sources are in
guard.py's docstring.
"""

ADV_INDICES = (37, 38, 39)
DATA_MAX_DEFAULT = 251
AUX_TYPES = (3, 5, 7, 8)
EXT_TYPES = (7, 8)              # the AUX types that carry the Common Extended Advertising Payload
# Extended Header field sizes in flag-bit order 0..6: AdvA, TargetA, CTEInfo, ADI, AuxPtr, SyncInfo, TxPower (octets)
EXT_FIELD_SIZES = (6, 6, 1, 2, 3, 18, 1)
# advertising PDU type -> (min, max) length; types not listed abort
ADV_LEN = {0: (6, 37), 2: (6, 37), 4: (6, 37), 6: (6, 37), 1: (12, 12), 3: (12, 12), 5: (34, 34), 7: (1, 64)}


def adv_len_ok(pdu_type, length):
    lo, hi = ADV_LEN.get(pdu_type & 0xF, (1, 0))
    return lo <= length <= hi


def aux_type_ok(pdu_type):
    return (pdu_type & 0xF) in AUX_TYPES


def ext_hdr_need(flags):
    """Octets the Extended Header Flags byte says the extended header holds (the flags byte included)."""
    return 1 + sum(n for b, n in enumerate(EXT_FIELD_SIZES) if flags >> b & 1)


def aux_ext_ok(pdu):
    """The extended-header rule (`aux_ext`) on a PDU, header octets first: (True, None) or (False, k) with k the
    index of the octet after which the receiver aborts. Types other than 7 and 8 always pass; octets missing from
    `pdu` count as not yet received."""
    if len(pdu) < 2 or (pdu[0] & 0xF) not in EXT_TYPES:
        return True, None
    length = pdu[1]
    if length == 0:
        return False, 1
    if len(pdu) < 3:
        return True, None
    eh = pdu[2] & 0x3F
    if eh > length - 1:
        return False, 2
    if eh == 0 or len(pdu) < 4:
        return True, None
    return (True, None) if ext_hdr_need(pdu[3]) <= eh else (False, 3)


def header_cut(pdu, adv, aux_only=True, aux_ext=None, max_len=DATA_MAX_DEFAULT, on_adv_aa=True):
    """What a guarded receiver (GuardedBleRx with these options) does with `pdu` (header octets first, no CRC):
    None = delivered whole, else (k, type_abort): it aborts after octet k (delivering pdu[:k + 1]); type_abort = the
    cut is the type or extended-header rule (`aborted_type`), else the length rule.

    adv: the channel takes the advertising rule (index 37-39). on_adv_aa: the channel is on the advertising access
    address (False: a channel following a connection, where the type rules never apply). aux_ext None follows
    aux_only, as in GuardedBleRx."""
    aux_ext = bool(aux_only) if aux_ext is None else bool(aux_ext)
    if len(pdu) < 2:
        return None
    t, length = pdu[0] & 0xF, pdu[1]
    rule = aux_only and not adv and on_adv_aa
    if rule and t not in AUX_TYPES:
        return 0, True
    if not (adv_len_ok(t, length) if adv else length <= max_len):
        return 1, False
    if rule and aux_ext:
        ok, k = aux_ext_ok(pdu)
        if not ok:
            return k, True
    return None
