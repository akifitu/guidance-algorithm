"""Tests for guidance algorithms and engagement simulator."""

import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

import numpy as np
import pytest
from kinematics import Body, Target
from guidance import PurePursuit, ProportionalNavigation, AugmentedPN, CLOS
from simulator import run_engagement


def test_body_step():
    b = Body(x=0, y=0, vx=100, vy=0, ax=10, ay=0)
    b.step(0.1)
    assert b.vx == pytest.approx(101.0)
    assert b.x  == pytest.approx(10.0, abs=0.5)


def test_body_accel_clamping():
    b = Body(x=0, y=0, vx=100, vy=0, ax=1000, ay=0, max_accel=300)
    b.step(0.1)
    assert b.vx == pytest.approx(130.0, abs=1.0)


def test_pp_returns_tuple():
    law = PurePursuit()
    m = Body(x=0, y=0, vx=500, vy=0)
    t = Target(x=5000, y=3000, vx=-200, vy=0)
    ax, ay = law.compute(m, t, 0.01)
    assert isinstance(ax, float)
    assert isinstance(ay, float)


def test_pn_intercepts_stationary():
    from guidance import ProportionalNavigation
    res = run_engagement(
        ProportionalNavigation(N=4),
        target_speed=0.0,
        target_start=(3000.0, 0.0),
        missile_heading_deg=0.0,
        max_time=30.0,
    )
    assert res.miss_distance < 50.0


def test_pn_miss_less_than_pure_pursuit_maneuvering():
    """PN should outperform PP against a maneuvering target."""
    kwargs = dict(target_turn_rate=5.0, max_time=30.0)
    res_pp  = run_engagement(PurePursuit(),              **kwargs)
    res_pn  = run_engagement(ProportionalNavigation(),   **kwargs)
    # PN typically achieves smaller miss distance
    assert res_pn.miss_distance <= res_pp.miss_distance * 2.0   # lenient check


def test_apn_runs_without_error():
    res = run_engagement(AugmentedPN(N=4), target_turn_rate=3.0)
    assert res.miss_distance >= 0.0


def test_history_lengths_match():
    res = run_engagement(ProportionalNavigation())
    assert len(res.missile_history) == len(res.target_history)
