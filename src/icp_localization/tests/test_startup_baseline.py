"""起動時基線長の安定確認、固定、品質ゲートと入力リセットの回帰試験。"""
from types import SimpleNamespace as NS

import pytest

from icp_localization.node import Localizer
from icp_localization.rtk_hybrid import RtkPrimaryArbitrator, RtkPrimaryConfig
from icp_localization.startup_baseline import StartupBaseline
from icp_localization.tracker import Tracker


def learn(baseline, value=.43, start=0.):
    for i in range(26):
        t = start + i * .1
        result = baseline.reject(t, t, value + (i % 3 - 1) * .001)
    assert result is None
    return baseline.reference_m


def test_waits_for_both_duration_and_sample_count_and_uses_median():
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(14):
        assert b.reject(i * .2, i * .2, .43) == 'rtk_baseline_learning'
    assert b.reference_m is None
    assert b.reject(2.8, 2.8, .431) is None
    assert b.reference_m == pytest.approx(.43)
    fast = StartupBaseline(RtkPrimaryConfig())
    for i in range(25):
        assert fast.reject(i * .01, i * .01, .31) == 'rtk_baseline_learning'
    assert fast.reference_m is None


@pytest.mark.parametrize('rejection', ['rtk_not_fix', 'rtk_low_satellites', 'rtk_heading_quality', 'rtk_stale_correction'])
def test_bad_quality_interrupts_learning(rejection):
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(18):
        b.reject(i * .1, i * .1, .43)
    assert b.reject(1.8, 1.8, .43, rejection) == rejection
    for i in range(19, 35):
        assert b.reject(i * .1, i * .1, .43) == 'rtk_baseline_learning'
    assert b.reference_m is None
    learn(b, start=3.5)


@pytest.mark.parametrize('value', [0., -.1, float('nan'), float('inf'), .09, 2.01])
def test_invalid_length_never_establishes_reference(value):
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(30):
        assert b.reject(i * .1, i * .1, value) == 'rtk_baseline_invalid_length'
    assert b.reference_m is None


def test_spike_and_unstable_series_do_not_establish_reference():
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(50):
        b.reject(i * .1, i * .1, .4 + (i % 2) * .02)
    assert b.reference_m is None
    for i in range(50, 65):
        b.reject(i * .1, i * .1, .4)
    b.reject(6.5, 6.5, 1.5)
    for i in range(66, 80):
        assert b.reject(i * .1, i * .1, .4) == 'rtk_baseline_learning'
    assert b.reference_m is None
    learn(b, value=.4, start=8.)


@pytest.mark.parametrize('receipt_gap', [False, True])
def test_gap_restarts_confirmation_and_duplicate_does_not_count(receipt_gap):
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(18):
        b.reject(i * .1, i * .1, .43)
    n = len(b.samples)
    assert b.reject(1.8, 1.7, .43) == 'rtk_baseline_out_of_order'
    assert len(b.samples) == n
    b.reject(3., 1.8 if receipt_gap else 3., .43)
    assert len(b.samples) == 1
    assert b.reference_m is None


def test_reference_is_fixed_across_shift_dropout_manual_and_lio_reset():
    arb = RtkPrimaryArbitrator(RtkPrimaryConfig(enabled=True))
    reference = learn(arb.baseline)
    for i in range(30, 150):
        t = i * .1
        assert arb.baseline.reject(t, t, .50) == 'rtk_baseline_out_of_range'
    assert arb.baseline.reference_m == reference
    assert arb.baseline.reject(15., 15., .50, 'rtk_not_fix') == 'rtk_not_fix'
    assert arb.baseline.reject(15.1, 15.1, reference + .04) is None
    assert arb.baseline.reject(15.2, 15.2, reference + .04001) == 'rtk_baseline_out_of_range'
    arb.clear_for_manual_pose()
    assert arb.baseline.reference_m == reference
    node = NS(core=Tracker(), rtk_hybrid=arb, odoms={}, clouds={})
    Localizer.invalidate_lio(node, 'lio_discontinuity_wait_gnss_fix')
    assert node.rtk_hybrid.baseline.reference_m == reference
    assert node.rtk_hybrid.baseline.reject(0., 0., .43) is None
    assert RtkPrimaryArbitrator(arb.config).baseline.reference_m is None


def test_reset_discards_unconfirmed_samples():
    b = StartupBaseline(RtkPrimaryConfig())
    for i in range(18):
        b.reject(i * .1, i * .1, .43)
    b.reset_stream()
    assert len(b.samples) == 0 and b.reference_m is None
    for i in range(15):
        assert b.reject(i * .1, i * .1, .32) == 'rtk_baseline_learning'


@pytest.mark.parametrize('params', [dict(baseline_min_samples=1), dict(baseline_min_samples=2.5),
                                   dict(baseline_initialize_s=0.), dict(baseline_stable_sigma_m=float('nan')),
                                   dict(baseline_minimum_m=2., baseline_maximum_m=.1)])
def test_invalid_calibration_configuration_rejected(params):
    with pytest.raises(ValueError):
        RtkPrimaryConfig(**params)
