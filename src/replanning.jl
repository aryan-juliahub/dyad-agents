# Stub (milestone M2). Planned API; no methods yet.

"""
    score(plan, events_of_person; params = ScoringParams()) -> Float64

Planned: Charypar–Nagel utility (logarithmic activity performance minus
travel disutility per mode, late-arrival and early-departure penalties).
"""
function score end

"""
    iterate!(scenario, n; strategies, rng)

Planned MATSim co-evolution loop: for each of `n` iterations run a fresh
[`QSim`](@ref) on the selected plans, score the experienced plans, then
for each person apply one strategy, chosen by weight: `ReRoute`,
`TimeAllocationMutator`, `ChangeMode`, or `BestPlanSelector`
(plain selection). Plans per person are capped (worst removed).
"""
function iterate! end
