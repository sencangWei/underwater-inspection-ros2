from pathlib import Path
import sys

import pytest


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_acoustic_startup_shadow import MAX_CLOCK_LEAD_NS, MAX_SEED_AGE_NS, check_packet


PACKET = dict(
    acoustic_anchor_ns=11_000_000_000,
    seed_reference_ns=12_250_000_000,
    evidence_available_ns=12_300_000_000,
    publish_ns=12_310_000_000,
    velocity_body_mps=[0.2, 0.01, -0.02],
    gravity_body_mps2=[0.1, 0.02, 9.81],
)
BOOT, UNTIL = 10_000_000_000, 20_000_000_000


def test_preserves_acoustic_age_separately_from_propagated_reference_age():
    receipt = 12_340_000_000
    actual = check_packet(PACKET, receipt, BOOT, UNTIL)
    assert actual == dict(receipt_ns=receipt, publish_to_receipt_ns=30_000_000,
                          reference_age_at_receipt_ns=90_000_000,
                          original_anchor_age_at_receipt_ns=1_340_000_000)


@pytest.mark.parametrize("receipt", [
    0,
    PACKET["publish_ns"] - MAX_CLOCK_LEAD_NS - 1,
    PACKET["seed_reference_ns"] + MAX_SEED_AGE_NS + 1,
])
def test_refuses_unknown_leading_or_expired_receiver_clock(receipt):
    with pytest.raises(ValueError, match="source clock or expired"):
        check_packet(PACKET, receipt, BOOT, UNTIL)


@pytest.mark.parametrize("key,value", [
    ("evidence_available_ns", PACKET["seed_reference_ns"] - 1),
    ("acoustic_anchor_ns", BOOT - 1),
    ("publish_ns", UNTIL + 1),
    ("seed_reference_ns", float(PACKET["seed_reference_ns"])),
    ("velocity_body_mps", [0., float("inf"), 0.]),
    ("gravity_body_mps2", [0., 9.81]),
])
def test_rejects_implausible_clock_order_or_vector_format(key, value):
    with pytest.raises(ValueError):
        check_packet(dict(PACKET, **{key: value}), PACKET["publish_ns"], BOOT, UNTIL)
