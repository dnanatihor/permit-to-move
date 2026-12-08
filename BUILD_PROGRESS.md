# Build progress

SPEC.md is the source of truth. Each step is committed only after `make test` passes.

- [x] 1. Scaffold (sections 4 and 5): repository tree, packaging, CI, configs, `types.py`, `config.py`, `tests/test_config.py`
- [ ] 2. Simulator (7.1): world, actors, device, sensors, faults, runner, `tests/test_sim.py`
- [ ] 3. Envelope and health (6.2, 6.3): `tests/test_envelope.py`, `tests/test_health.py`
- [ ] 4. Proof, permit, gate and stop sequencer (6.4 to 6.7): `tests/test_proof.py`, `tests/test_permit_gate.py`, `tests/test_stop.py`
- [ ] 5. Handoff, pre-action checks, supervisor loop and audit (6.8 to 6.11): `tests/test_handoff.py`, `tests/test_preaction.py`
- [ ] 6. Controllers and baselines (section 8): nominal, reactive, watchdog, permit, permit_no_derate
- [ ] 7. Scenarios and StopBench (sections 9 and 10): 24 hazard and 10 safe scenarios, oracle, metrics, runner, golden logs, `tests/test_stopbench.py`, `tests/test_oracle_isolation.py`
- [ ] 8. Replay, rendering and agent interface (7.2, 7.3, 9.3): `tests/test_replay.py`, `tests/test_mcp_server.py`
- [ ] 9. Hardening, README, demo and Home Assistant bridge (7.4)
