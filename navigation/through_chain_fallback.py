"""Explicit test-only refusal/delay of the second proposal, after the first moving commit."""

from navigation.through_chain import ThroughChainMission, ThroughChainNavigator


class ThroughChainFallbackNavigator(ThroughChainNavigator):
    def _submit(self, step, state, previous, reference):
        role = self.async_role
        if self.active_splices == 1 and self.fallback_role == 'late':
            self.async_role = 'late'
        try:
            return super()._submit(step, state, previous, reference)
        finally:
            self.async_role = role

    def _activate(self, step, state, tx, charge, budget, prefix, old_charge, service):
        if (self.active_splices == 1 and self.fallback_role == 'reject'
                and service < self.sight['active_planning_budget_s']):
            self.event({'kind': 'through_second_commit_denial_injected', 'time_s': step.time_s,
                        'request_id': tx['request']['request_id'],
                        'candidate_bundle_sha256': tx['through_leg'].certificate[
                            'certificate_sha256'], 'planning_service_wall_s': service,
                        'retained_bundle_sha256': self.plan.leg.certificate['certificate_sha256']})
            return self._reject(step, 'INJECTED_SECOND_COMMIT_DENIAL')
        return super()._activate(step, state, tx, charge, budget, prefix, old_charge, service)


class ThroughChainFallbackMission(ThroughChainMission):
    navigator_type = ThroughChainFallbackNavigator

    def __init__(self, *args, fallback_role, **kwargs):
        if fallback_role not in {'baseline', 'reject', 'late'}:
            raise ValueError('Unknown in-flight second-proposal fallback role')
        super().__init__(*args, chain_role='baseline' if fallback_role == 'baseline'
                         else 'nominal', **kwargs)
        self.navigator.fallback_role = fallback_role
        self.protocol['through_chain_fallback'] = {'role': fallback_role}
