#!/usr/bin/env python3
"""Summarize ONE ODD JSONL session; never turn a STOP request into a success claim."""
import argparse
from collections import Counter
import json
from pathlib import Path


def summarize(records):
    states=Counter(); causes=Counter(); requests=0; acknowledgements=0; sessions=set()
    first_required=None; first_confirmed=None; actuation=False
    for r in records:
        if r.get('event') == 'odd_stop_request': requests += 1
        if r.get('event') == 'odd_stop_response' and r.get('success') is True: acknowledgements += 1
        if r.get('event') != 'odd_status': continue
        sessions.add(r['session_id'])
        states[r['state']] += 1
        causes.update(x['code'] for x in r.get('reasons', []))
        actuation |= r.get('stop_actuation_enabled') is True
        if first_required is None and r.get('stop_required') is True: first_required=r
        if first_required is not None and first_confirmed is None and r.get('stop_confirmed') is True: first_confirmed=r
    if len(sessions) != 1:
        raise ValueError('Expected exactly one nonempty ODD session log')
    return {
        'session_id': next(iter(sessions)), 'status_sample_counts':dict(states),
        'reason_sample_counts_not_independent_trials':dict(causes),
        'monitor_stop_actuation_enabled':actuation,
        'stop_requests_logged':requests, 'successful_service_responses':acknowledgements,
        'policy_stop_required_observed':first_required is not None,
        'physical_standstill_confirmed_observed':first_confirmed is not None,
        'requirement_to_standstill_wall_s':
            first_confirmed['elapsed_wall_s']-first_required['elapsed_wall_s'] if first_confirmed else None,
        'requirement_to_standstill_carla_sim_s':
            first_confirmed['carla_sim_time']-first_required['carla_sim_time']
            if first_confirmed and first_required.get('carla_sim_time') is not None else None,
        'interpretation':'Observed stop is not collision-free MRM proof; no fault injection onset or causal attribution is inferred.',
    }


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('jsonl',type=Path)
    args=parser.parse_args()
    records=[]
    for i,line in enumerate(args.jsonl.read_text(encoding='utf-8').splitlines(),1):
        if not line.strip(): continue
        try:
            row=json.loads(line)
            if not isinstance(row,dict): raise ValueError('Expected an object')
            records.append(row)
        except ValueError as exc:
            raise SystemExit(f'Malformed JSONL line {i}; refusing partial summary: {exc}')
    print(json.dumps(summarize(records),ensure_ascii=False,indent=2,allow_nan=False))


if __name__=='__main__': main()
