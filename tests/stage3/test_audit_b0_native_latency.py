from pathlib import Path
import sys

import pytest

sys.path.insert(0,str(Path(__file__).resolve().parents[2] / "stage3"))
from audit_b0_native_latency import metrics, samples


def test_exact_stamp_join_tolerates_out_of_order_thread_logging():
    text = [
        '[B0_PIPE_LATENCY_PUBLISH] frame_ns=20 dequeued_steady_ns=150 full_state_callback=1 finished_steady_ns=155',
        '[B0_PIPE_LATENCY_INGEST] frame_ns=20 camera=1 enqueue_steady_ns=90 input_loss=0',
        '[B0_PIPE_LATENCY_DETECT] frame_ns=20 camera=0 dequeued_steady_ns=100 imu_wait_ns=0 detect_ns=1 ready_steady_ns=105',
        '[B0_PIPE_LATENCY_DETECT] frame_ns=20 camera=1 dequeued_steady_ns=102 imu_wait_ns=0 detect_ns=1 ready_steady_ns=107',
        '[B0_PIPE_LATENCY_MATCH] frame_ns=20 dequeued_steady_ns=108 prior_wait_and_prep_ns=0 state_insertion_ns=1 association_ns=1 ready_steady_ns=111',
        '[B0_PIPE_LATENCY_BACKEND] frame_ns=20 dequeued_steady_ns=112 solve_ns=10 marginal_ns=10 keyframe_export_ns=0 covariance_ms=1e-6 ready_steady_ns=149',
        '[B0_PIPE_LATENCY_INGEST] frame_ns=20 camera=0 enqueue_steady_ns=80 input_loss=0',
    ]
    rows, missing = metrics(samples(text,10,25))
    assert missing=={}
    assert rows[0]['worker_to_publish_ms']==pytest.approx(55e-6)
    assert rows[0]['ingest_to_publish_ms']==pytest.approx(75e-6)
    assert rows[0]['max_eye_ingest_queue_ms']==pytest.approx(20e-6)
    partial, missing = metrics(samples(text[:1],10,25))
    assert not partial
    assert missing['MATCH']==1
    with pytest.raises(ValueError,match='duplicate'):
        samples([text[0],text[0]],10,25)
