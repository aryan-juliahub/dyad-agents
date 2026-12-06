# The ModelingToolkit extension, on a two-state model. Opt-in: needs ModelingToolkit and
# OrdinaryDiffEqDefault in the active environments, e.g.
#   DYADAGENTS_TEST_MTK=1 julia --project=scenarios/lisbon/cosim test/test_coupling_mtk.jl
get(ENV, "DYADAGENTS_TEST_MTK", "") == "1" && include(joinpath(@__DIR__, "mtk", "coupling_mtk.jl"))
