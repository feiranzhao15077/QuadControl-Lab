"""Fault injection is confined to the in-flight second request and never changes owner."""

from types import SimpleNamespace

import pytest

from navigation.through_chain import ThroughChainNavigator
from navigation.through_chain_fallback import ThroughChainFallbackNavigator


@pytest.mark.parametrize('ordinal,role,expected', [(0, 'late', 'nominal'),
                                                  (1, 'late', 'late'),
                                                  (1, 'reject', 'nominal')])
def test_delay_only_changes_second_request_and_always_restores_role(
        monkeypatch, ordinal, role, expected):
    nav = object.__new__(ThroughChainFallbackNavigator)
    nav.active_splices, nav.fallback_role, nav.async_role = ordinal, role, 'nominal'
    observed = []

    def submit(owner, *args):
        observed.append(owner.async_role)
        raise ValueError('simulated submission error')

    monkeypatch.setattr(ThroughChainNavigator, '_submit', submit)
    with pytest.raises(ValueError, match='submission error'):
        nav._submit(None, None, None, None)
    assert observed == [expected] and nav.async_role == 'nominal'


def test_valid_second_denial_keeps_original_plan_and_certificate():
    nav = object.__new__(ThroughChainFallbackNavigator)
    nav.active_splices, nav.fallback_role = 1, 'reject'
    nav.plan = SimpleNamespace(leg=SimpleNamespace(certificate={'certificate_sha256': 'retained'}))
    old = nav.plan
    nav.sight = {'active_planning_budget_s': .1}
    tx = {'request': {'request_id': 'second'}, 'through_leg': SimpleNamespace(
        certificate={'certificate_sha256': 'candidate'})}
    events, rejected = [], []
    nav.event = events.append
    nav._reject = lambda step, reason: rejected.append(reason)
    nav._activate(SimpleNamespace(time_s=61.58), None, tx, 0., 0., 0., 0., .08)
    assert nav.plan is old and nav.active_splices == 1
    assert rejected == ['INJECTED_SECOND_COMMIT_DENIAL']
    assert events[0]['retained_bundle_sha256'] == 'retained'
    assert events[0]['candidate_bundle_sha256'] == 'candidate'


@pytest.mark.parametrize('ordinal,service', [(0, .08), (1, .101)])
def test_first_commit_and_overrun_are_delegated_to_original_admission(
        monkeypatch, ordinal, service):
    nav = object.__new__(ThroughChainFallbackNavigator)
    nav.active_splices, nav.fallback_role = ordinal, 'reject'
    nav.sight = {'active_planning_budget_s': .1}
    delegated = []
    monkeypatch.setattr(ThroughChainNavigator, '_activate', lambda *args: delegated.append(args))
    nav._activate(None, None, {}, 0., 0., 0., 0., service)
    assert len(delegated) == 1 and delegated[0][-1] == service
